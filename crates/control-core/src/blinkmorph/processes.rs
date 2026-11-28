//! Fixed-profile local child ownership. HTTP supplies only an enum, never argv.
use serde::{Deserialize, Serialize};
use std::{
    collections::BTreeMap,
    path::PathBuf,
    process::{Child, Command, Stdio},
    time::{Duration, Instant},
};
#[derive(Clone, Copy, Debug, Deserialize, Serialize, PartialEq, Eq, PartialOrd, Ord)]
#[serde(rename_all = "snake_case")]
pub enum Profile {
    Receiver,
    Record,
    Replay,
}
#[derive(Clone)]
pub struct ProfileSpec {
    profile: Profile,
    executable: PathBuf,
    args: Vec<String>,
    timeout: Duration,
    stop_file: Option<PathBuf>,
    config_file: Option<PathBuf>,
}
impl ProfileSpec {
    /// Fixed non-native mocap-service commands. All paths are supplied by trusted
    /// startup configuration. The HTTP API has no path or argument fields.
    pub fn pico_v2(
        profile: Profile,
        executable: PathBuf,
        config: PathBuf,
        token_file: PathBuf,
        record_dir: PathBuf,
        stop_file: PathBuf,
        timeout: Duration,
    ) -> Result<Self, String> {
        if [&executable, &config, &token_file, &record_dir, &stop_file]
            .iter()
            .any(|p| !p.is_absolute())
            || timeout.is_zero()
            || timeout > Duration::from_secs(300)
        {
            return Err("absolute paths and timeout in 1..=300 seconds required".into());
        }
        if executable.file_name().and_then(|s| s.to_str()) != Some("mocap-service") {
            return Err("mocap-service executable required".into());
        }
        let text = |p: &PathBuf| {
            p.to_str()
                .map(String::from)
                .ok_or_else(|| "UTF-8 paths required".to_string())
        };
        let mut args = vec![
            if profile == Profile::Replay {
                "replay-v2"
            } else {
                "receive-v2"
            }
            .into(),
            "--config".into(),
            text(&config)?,
            "--token-file".into(),
            text(&token_file)?,
            "--seconds".into(),
            timeout.as_secs().max(1).to_string(),
        ];
        if profile == Profile::Replay {
            args.extend([
                "--endpoint".into(),
                "ws://127.0.0.1:8773/v2/mocap/replay".into(),
                "--record-dir".into(),
                text(&record_dir)?,
            ]);
        } else {
            args.extend([
                "--listen".into(),
                "127.0.0.1:8773".into(),
                "--stop-file".into(),
                text(&stop_file)?,
            ]);
            if profile == Profile::Record {
                args.extend(["--record-dir".into(), text(&record_dir)?]);
            }
        }
        ensure_offline_config(&config)?;
        Ok(Self {
            profile,
            executable,
            args,
            timeout,
            config_file: Some(config),
            stop_file: if profile == Profile::Replay {
                None
            } else {
                Some(stop_file)
            },
        })
    }
    #[cfg(test)]
    fn synthetic(
        profile: Profile,
        executable: PathBuf,
        args: Vec<String>,
        timeout: Duration,
    ) -> Result<Self, String> {
        Ok(Self {
            profile,
            executable,
            args,
            timeout,
            stop_file: None,
            config_file: None,
        })
    }
}
#[derive(Clone, Debug, Serialize)]
pub struct ProcessStatus {
    pub profile: Profile,
    pub enabled: bool,
    pub phase: String,
    pub pid: Option<u32>,
    pub exit_code: Option<i32>,
    pub reason: Option<String>,
    pub source_kind: String,
}
struct Running {
    child: Child,
    deadline: Instant,
}
pub struct ProcessManager {
    specs: BTreeMap<Profile, ProfileSpec>,
    running: BTreeMap<Profile, Running>,
    status: BTreeMap<Profile, ProcessStatus>,
}
impl Default for ProcessManager {
    fn default() -> Self {
        Self::new(vec![]).expect("empty profiles")
    }
}
impl ProcessManager {
    pub fn new(specs: Vec<ProfileSpec>) -> Result<Self, String> {
        let mut manager = Self {
            specs: BTreeMap::new(),
            running: BTreeMap::new(),
            status: BTreeMap::new(),
        };
        for p in [Profile::Receiver, Profile::Record, Profile::Replay] {
            manager.status.insert(
                p,
                ProcessStatus {
                    profile: p,
                    enabled: false,
                    phase: "disabled".into(),
                    pid: None,
                    exit_code: None,
                    reason: Some("profile_not_configured".into()),
                    source_kind: match p {
                        Profile::Replay => "replay",
                        Profile::Receiver => "offline_receiver",
                        Profile::Record => "offline_recording",
                    }
                    .into(),
                },
            );
        }
        for spec in specs {
            let p = spec.profile;
            if manager.specs.contains_key(&p) {
                return Err("duplicate profile".into());
            }
            manager.specs.insert(p, spec);
            let s = manager.status.get_mut(&p).unwrap();
            s.enabled = true;
            s.phase = "stopped".into();
            s.reason = None;
        }
        Ok(manager)
    }
    pub fn start(&mut self, p: Profile) -> Result<ProcessStatus, String> {
        self.maintain();
        if self.running.contains_key(&p) {
            return Err("profile_already_running".into());
        }
        if (p == Profile::Record
            && (self.running.contains_key(&Profile::Receiver)
                || self.running.contains_key(&Profile::Replay)))
            || ((p == Profile::Receiver || p == Profile::Replay)
                && self.running.contains_key(&Profile::Record))
        {
            return Err("receiver_record_or_replay_conflict".into());
        }
        let spec = self.specs.get(&p).ok_or("profile_disabled")?;
        if spec
            .stop_file
            .as_ref()
            .is_some_and(|path| path.try_exists().unwrap_or(true))
        {
            return Err("stop_file_already_exists".into());
        }
        if let Some(path) = &spec.config_file {
            ensure_offline_config(path)?;
        }
        let result = Command::new(&spec.executable)
            .args(&spec.args)
            .stdin(Stdio::null())
            .stdout(Stdio::null())
            .stderr(Stdio::null())
            .spawn();
        match result {
            Ok(child) => {
                let pid = child.id();
                self.running.insert(
                    p,
                    Running {
                        child,
                        deadline: Instant::now() + spec.timeout,
                    },
                );
                let s = self.status.get_mut(&p).unwrap();
                s.phase = "running".into();
                s.pid = Some(pid);
                s.exit_code = None;
                s.reason = None;
                Ok(s.clone())
            }
            Err(e) => {
                let s = self.status.get_mut(&p).unwrap();
                s.phase = "failed".into();
                s.reason = Some(format!("spawn_failed: {e}"));
                Err("spawn_failed".into())
            }
        }
    }
    pub fn stop(&mut self, p: Profile) -> Result<ProcessStatus, String> {
        if !self.specs.contains_key(&p) {
            return Err("profile_disabled".into());
        }
        if let Some(mut run) = self.running.remove(&p) {
            let result = finish(&mut run.child, self.specs[&p].stop_file.as_ref());
            let s = self.status.get_mut(&p).unwrap();
            s.phase = "stopped".into();
            s.pid = None;
            s.exit_code = result.ok().and_then(|x| x.code());
            s.reason = Some("operator_stop".into());
        }
        Ok(self.status[&p].clone())
    }
    pub fn maintain(&mut self) {
        let keys: Vec<_> = self.running.keys().copied().collect();
        for p in keys {
            let r = self.running.get_mut(&p).unwrap();
            let result = r.child.try_wait();
            let (phase, reason, exit) = match result {
                Ok(Some(status)) => (
                    if status.success() { "exited" } else { "failed" },
                    Some("process_exited".into()),
                    status.code(),
                ),
                Err(e) => ("failed", Some(format!("wait_failed: {e}")), None),
                Ok(None) if Instant::now() >= r.deadline => {
                    let exit = finish(&mut r.child, self.specs[&p].stop_file.as_ref())
                        .ok()
                        .and_then(|x| x.code());
                    ("timed_out", Some("profile_timeout".into()), exit)
                }
                Ok(None) => continue,
            };
            if let Some(mut run) = self.running.remove(&p) {
                let _ = run.child.kill();
                let _ = run.child.wait();
            }
            let s = self.status.get_mut(&p).unwrap();
            s.phase = phase.into();
            s.reason = reason;
            s.exit_code = exit;
            s.pid = None;
        }
    }
    pub fn snapshot(&mut self) -> Vec<ProcessStatus> {
        self.maintain();
        self.status.values().cloned().collect()
    }
    pub fn stop_all(&mut self) {
        let keys: Vec<_> = self.running.keys().copied().collect();
        for p in keys {
            let _ = self.stop(p);
        }
    }
}
fn ensure_offline_config(path: &PathBuf) -> Result<(), String> {
    use std::io::Read;
    let file = std::fs::File::open(path).map_err(|e| format!("profile_config_unavailable:{e}"))?;
    if !file.metadata().map_err(|e| e.to_string())?.is_file() {
        return Err("profile_config_not_regular".into());
    }
    let mut bytes = Vec::new();
    file.take(65537)
        .read_to_end(&mut bytes)
        .map_err(|e| e.to_string())?;
    if bytes.len() > 65536 {
        return Err("profile_config_limit".into());
    }
    let v: serde_json::Value =
        serde_json::from_slice(&bytes).map_err(|_| "profile_config_invalid")?;
    if v["schema"] != "embodied.mocap.receiver-config/v2"
        || v["native_enabled"] != false
        || v["calibration_status"] != "synthetic_fixture"
    {
        return Err("only_native_disabled_synthetic_fixture_config_allowed".into());
    }
    Ok(())
}

fn finish(
    child: &mut Child,
    stop_file: Option<&PathBuf>,
) -> std::io::Result<std::process::ExitStatus> {
    if let Some(status) = child.try_wait()? {
        return Ok(status);
    }
    let marker = stop_file.and_then(|path| {
        std::fs::OpenOptions::new()
            .write(true)
            .create_new(true)
            .open(path)
            .ok()
            .map(|_| path)
    });
    if marker.is_some() {
        let deadline = Instant::now() + Duration::from_millis(500);
        while Instant::now() < deadline {
            if let Ok(Some(status)) = child.try_wait() {
                let _ = std::fs::remove_file(marker.unwrap());
                return Ok(status);
            }
            std::thread::sleep(Duration::from_millis(10));
        }
    }
    let _ = child.kill();
    let result = child.wait();
    if let Some(path) = marker {
        let _ = std::fs::remove_file(path);
    }
    result
}

impl Drop for ProcessManager {
    fn drop(&mut self) {
        self.stop_all();
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    fn spec(profile: Profile, arg: &str, timeout: Duration) -> ProfileSpec {
        ProfileSpec::synthetic(profile, "/bin/sleep".into(), vec![arg.into()], timeout).unwrap()
    }
    #[test]
    fn child_failure_isolation_stop_and_timeout() {
        let mut m = ProcessManager::new(vec![
            spec(Profile::Receiver, "5", Duration::from_secs(1)),
            spec(Profile::Replay, "5", Duration::from_millis(10)),
            spec(Profile::Record, "invalid", Duration::from_secs(1)),
        ])
        .unwrap();
        assert_eq!(m.start(Profile::Receiver).unwrap().phase, "running");
        assert!(m.start(Profile::Replay).is_ok());
        m.stop(Profile::Replay).unwrap();
        m.stop(Profile::Receiver).unwrap();
        assert!(m.start(Profile::Replay).is_ok());
        std::thread::sleep(Duration::from_millis(25));
        assert_eq!(
            m.snapshot()
                .iter()
                .find(|s| s.profile == Profile::Replay)
                .unwrap()
                .phase,
            "timed_out"
        );
        m.start(Profile::Record).unwrap();
        std::thread::sleep(Duration::from_millis(25));
        let s = m
            .snapshot()
            .into_iter()
            .find(|s| s.profile == Profile::Record)
            .unwrap();
        assert_eq!(s.phase, "failed");
        assert!(s.exit_code.is_some());
    }
    #[test]
    fn disabled_and_spawn_failure() {
        let mut m = ProcessManager::default();
        assert!(m.start(Profile::Receiver).is_err());
        let p = ProfileSpec::synthetic(
            Profile::Receiver,
            "/missing/blinkmorph-helper".into(),
            vec![],
            Duration::from_secs(1),
        )
        .unwrap();
        let mut m = ProcessManager::new(vec![p]).unwrap();
        assert!(m.start(Profile::Receiver).is_err());
        assert_eq!(m.snapshot()[0].phase, "failed");
    }
    #[test]
    fn fixed_argv_and_native_config_cannot_be_enabled() {
        let dir = std::env::temp_dir().join(format!("blinkmorph-profile-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let config = dir.join("config.json");
        std::fs::write(&config,r#"{"schema":"embodied.mocap.receiver-config/v2","native_enabled":false,"calibration_status":"synthetic_fixture"}"#).unwrap();
        let build = || {
            ProfileSpec::pico_v2(
                Profile::Receiver,
                dir.join("mocap-service"),
                config.clone(),
                dir.join("token"),
                dir.join("record"),
                dir.join("stop"),
                Duration::from_secs(3),
            )
        };
        let spec = build().unwrap();
        assert_eq!(spec.args[0], "receive-v2");
        assert!(!spec.args.iter().any(|s| s.contains("native")));
        let mut manager = ProcessManager::new(vec![spec]).unwrap();
        std::fs::write(&config,r#"{"schema":"embodied.mocap.receiver-config/v2","native_enabled":true,"calibration_status":"verified"}"#).unwrap();
        assert!(manager
            .start(Profile::Receiver)
            .unwrap_err()
            .contains("native_disabled"));
        assert!(build().is_err());
        std::fs::remove_dir_all(dir).unwrap();
    }
    #[test]
    fn graceful_marker_allows_helper_flush() {
        let dir = std::env::temp_dir().join(format!("blinkmorph-flush-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let marker = dir.join("stop");
        let flushed = dir.join("flushed");
        let mut spec=ProfileSpec::synthetic(Profile::Record,"/usr/bin/python3".into(),vec!["-c".into(),"import pathlib,sys,time; marker=pathlib.Path(sys.argv[1]); output=pathlib.Path(sys.argv[2]);\nwhile not marker.exists(): time.sleep(0.005)\noutput.write_text('complete')".into(),marker.to_str().unwrap().into(),flushed.to_str().unwrap().into()],Duration::from_secs(3)).unwrap();
        spec.stop_file = Some(marker.clone());
        let mut manager = ProcessManager::new(vec![spec]).unwrap();
        manager.start(Profile::Record).unwrap();
        let result = manager.stop(Profile::Record).unwrap();
        assert_eq!(result.exit_code, Some(0));
        assert_eq!(std::fs::read_to_string(flushed).unwrap(), "complete");
        assert!(!marker.exists());
        std::fs::remove_dir_all(dir).unwrap();
    }
    #[test]
    fn drop_kills_owned_child() {
        let mut m = ProcessManager::new(vec![spec(Profile::Receiver, "5", Duration::from_secs(5))])
            .unwrap();
        let pid = m.start(Profile::Receiver).unwrap().pid.unwrap();
        drop(m);
        assert!(!std::path::Path::new(&format!("/proc/{pid}")).exists());
    }
}
