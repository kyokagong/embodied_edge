#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::atomic::{AtomicU64, Ordering};
    static NEXT: AtomicU64 = AtomicU64::new(0);
    fn temp() -> PathBuf {
        let p = std::env::temp_dir().join(format!(
            "edge-stack-unit-{}-{}",
            std::process::id(),
            NEXT.fetch_add(1, Ordering::Relaxed)
        ));
        fs::create_dir_all(&p).unwrap();
        fs::set_permissions(&p, fs::Permissions::from_mode(0o700)).unwrap();
        p
    }
    #[test]
    fn blinkmorph_resource_identity_requires_known_hash_and_matching_q1_metadata() {
        let metadata = serde_json::json!({
            "iteration":6000,"goal_version":2,"kp_goal_version":10,
            "goal_anchor":"reference","human_interface":true,"robot":{"robot":"q1"}
        });
        let sha6000 = "16b375b0e98f3f807b3ceeb55456e30b274110e564fd88e39ac2429757ee8156";
        let sha5000 = "85e91489dc1308a6066ab80441b389f395ccc8f200f03c88d007af610b820323";
        assert_eq!(
            blinkmorph_resource_identity(sha6000, &metadata).unwrap(),
            "q1-blinkmorph-6000-16b375b0e98f3f80"
        );
        assert!(blinkmorph_resource_identity(sha5000, &metadata).is_err());
        assert!(blinkmorph_resource_identity(&"0".repeat(64), &metadata).is_err());
        let mut old = metadata.clone();
        old["iteration"] = 5000.into();
        assert_eq!(
            blinkmorph_resource_identity(sha5000, &old).unwrap(),
            "q1-blinkmorph-5000-85e91489dc1308a6"
        );
        assert!(blinkmorph_resource_identity(sha6000, &old).is_err());
        for (field, value) in [
            ("iteration", serde_json::json!(7000)),
            ("goal_version", serde_json::json!(1)),
            ("kp_goal_version", serde_json::json!(9)),
            ("goal_anchor", serde_json::json!("actual")),
            ("human_interface", serde_json::json!(false)),
            ("robot", serde_json::json!({"robot":"bumi"})),
        ] {
            let mut changed = metadata.clone();
            changed[field] = value;
            assert!(
                blinkmorph_resource_identity(sha6000, &changed).is_err(),
                "accepted changed {field}"
            );
        }
    }
    #[test]
    #[ignore = "requires BLINKMORPH_PACKAGE and BLINKMORPH_6000_PACKAGE"]
    fn approved_blinkmorph_versions_pass_resource_preflight() {
        for variable in ["BLINKMORPH_PACKAGE", "BLINKMORPH_6000_PACKAGE"] {
            let root = std::env::var_os(variable).expect(variable);
            validate_package(Path::new(&root)).unwrap();
        }
        let resources =
            Path::new(env!("CARGO_MANIFEST_DIR")).join("../../resources/policies/q1/blinkmorph");
        for release in [
            "q1-blinkmorph-5000-85e91489dc1308a6",
            "q1-blinkmorph-6000-16b375b0e98f3f80",
        ] {
            validate_package(&resources.join(release).canonicalize().unwrap()).unwrap();
        }
    }
    #[test]
    #[ignore = "requires the locally imported6000 release"]
    fn resource_preflight_rejects_spoofed_release_identity_and_qualification() {
        fn copy_tree(source: &Path, destination: &Path) {
            fs::create_dir(destination).unwrap();
            for entry in fs::read_dir(source).unwrap() {
                let entry = entry.unwrap();
                let target = destination.join(entry.file_name());
                if entry.file_type().unwrap().is_dir() {
                    copy_tree(&entry.path(), &target);
                } else {
                    fs::copy(entry.path(), target).unwrap();
                }
            }
        }
        let source = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../resources/policies/q1/blinkmorph/q1-blinkmorph-6000-16b375b0e98f3f80");
        let root = temp();
        let package = root.join("release");
        copy_tree(&source, &package);
        let file = package.join("release.json");
        let original = fs::read(&file).unwrap();
        let valid: serde_json::Value = serde_json::from_slice(&original).unwrap();
        for (field, value) in [
            (
                "release_id",
                serde_json::json!("q1-blinkmorph-5000-85e91489dc1308a6"),
            ),
            (
                "source_manifest_sha256",
                serde_json::json!(
                    "85e91489dc1308a6066ab80441b389f395ccc8f200f03c88d007af610b820323"
                ),
            ),
            ("hardware_qualified", serde_json::json!(true)),
        ] {
            let mut changed = valid.clone();
            changed[field] = value;
            fs::write(&file, serde_json::to_vec(&changed).unwrap()).unwrap();
            assert!(
                validate_package(&package).is_err(),
                "accepted changed {field}"
            );
        }
        fs::write(file, original).unwrap();
        validate_package(&package).unwrap();
        fs::remove_dir_all(root).unwrap();
    }
    fn sleeper(name: &str, seconds: &str) -> PreparedService {
        PreparedService {
            name: name.into(),
            program: "/bin/sleep".into(),
            args: vec![seconds.into()],
            tcp: None,
            stop_file: None,
        }
    }
    fn prepared(services: Vec<PreparedService>) -> PreparedStack {
        PreparedStack {
            root: "/tmp".into(),
            services,
            startup_timeout: Duration::from_millis(200),
            stop_timeout: Duration::from_millis(100),
        }
    }
    #[test]
    fn child_exit_is_health_failure_and_owned_children_are_reaped() {
        let mut stack = Supervisor::start(prepared(vec![
            sleeper("short", "0.3"),
            sleeper("long", "30"),
        ]))
        .unwrap();
        let ids: Vec<u32> = stack.children.iter().map(|(_, c)| c.id()).collect();
        thread::sleep(Duration::from_millis(350));
        assert!(stack.health().unwrap().iter().any(|h| !h.running));
        assert!(
            Path::new(&format!("/proc/{}", ids[0])).exists(),
            "health reaped child identity before group cleanup"
        );
        stack.stop().unwrap();
        assert!(ids
            .iter()
            .all(|id| !Path::new(&format!("/proc/{id}")).exists()));
    }
    #[test]
    fn failed_start_rolls_back_children_and_drop_cleans_up() {
        let tid = unsafe { libc::syscall(libc::SYS_gettid) };
        let child_path = format!("/proc/self/task/{tid}/children");
        let before = fs::read_to_string(&child_path).unwrap();
        let mut bad = sleeper("bad", "30");
        bad.program = "/missing/program".into();
        assert!(Supervisor::start(prepared(vec![sleeper("first", "30"), bad])).is_err());
        // Child ownership is observable at the kernel boundary: no zombie or running child remains.
        let after = fs::read_to_string(&child_path).unwrap();
        assert_eq!(after, before, "partial startup leaked children");
        let stack = Supervisor::start(prepared(vec![sleeper("first", "30")])).unwrap();
        let id = stack.children[0].1.id();
        drop(stack);
        assert!(!Path::new(&format!("/proc/{id}")).exists());
    }
    fn runtime_fixture(root: &Path) -> SoftwareStack {
        fs::create_dir_all(root.join("bin")).unwrap();
        fs::copy("/bin/sleep", root.join("bin/q1-execution-v3")).unwrap();
        fs::write(root.join("key"), "01234567890123456789012345678901").unwrap();
        fs::set_permissions(root.join("key"), fs::Permissions::from_mode(0o600)).unwrap();
        SoftwareStack::parse(
            r#"apiVersion: embodied.edge/v1alpha1
kind: SoftwareStack
name: test
automaticMotionResume: false
startupTimeoutMs: 100
stopTimeoutMs: 100
services:
  runtime:
    program: q1-execution-v3
    args: [mock-server, --key-file, key, --ownership-lock, mock.lock]
    dependsOn: []
"#,
        )
        .unwrap()
    }
    #[test]
    fn preflight_checks_every_program_and_file_before_launch_and_rejects_escaping_paths() {
        let root = temp();
        let mut stack = runtime_fixture(&root);
        assert!(stack.preflight(&root, Path::new("bin")).is_ok());
        let mut second = stack.services["runtime"].clone();
        second.args[2] = "missing-key".into();
        second.depends_on = vec!["runtime".into()];
        stack.services.insert("second".into(), second);
        assert!(stack.preflight(&root, Path::new("bin")).is_err());
        stack.services.remove("second");
        stack.services.get_mut("runtime").unwrap().args[2] = "../key".into();
        assert!(stack.preflight(&root, Path::new("bin")).is_err());
        stack.services.get_mut("runtime").unwrap().args[2] = "key".into();
        fs::remove_file(root.join("bin/q1-execution-v3")).unwrap();
        assert!(stack.preflight(&root, Path::new("bin")).is_err());
        fs::remove_dir_all(root).unwrap();
    }
    #[test]
    fn staged_releases_are_immutable_and_activate_revert_never_launch() {
        let root = temp();
        let state = root.join("state");
        let stack = runtime_fixture(&root);
        stage(stack.clone(), &root, Path::new("bin"), &state, "a").unwrap();
        assert!(stage(stack.clone(), &root, Path::new("bin"), &state, "a").is_err());
        activate(&state, "a").unwrap();
        stage(stack, &root, Path::new("bin"), &state, "b").unwrap();
        activate(&state, "b").unwrap();
        revert(&state).unwrap();
        assert_eq!(selection(&state).unwrap().active.as_deref(), Some("a"));
        assert_eq!(selection(&state).unwrap().previous.as_deref(), Some("b"));
        assert!(!state.join("health.json").exists());
        fs::remove_file(root.join("key")).unwrap();
        assert!(activate(&state, "b").is_err());
        assert_eq!(selection(&state).unwrap().active.as_deref(), Some("a"));
        fs::remove_dir_all(root).unwrap();
    }
    #[test]
    fn staged_release_rejects_changed_but_otherwise_valid_configuration_or_binary() {
        let root = temp();
        let state = root.join("state");
        let stack = runtime_fixture(&root);
        stage(stack, &root, Path::new("bin"), &state, "a").unwrap();
        fs::write(root.join("key"), "12345678901234567890123456789012").unwrap();
        assert!(
            activate(&state, "a").is_err(),
            "changed credentials silently changed a staged release"
        );
        fs::remove_dir_all(root).unwrap();
    }
    #[test]
    fn stop_file_is_graceful_first_then_bounded_force_stop() {
        let root = temp();
        let mut service = sleeper("wait", "30");
        service.stop_file = Some(root.join("stop"));
        let mut stack = Supervisor::start(prepared(vec![service])).unwrap();
        let id = stack.children[0].1.id();
        let at = Instant::now();
        stack.stop().unwrap();
        assert!(at.elapsed() < Duration::from_secs(1));
        assert!(root.join("stop").is_file());
        assert!(!Path::new(&format!("/proc/{id}")).exists());
        fs::remove_dir_all(root).unwrap();
    }
    thread_local! {
        static SIGNALS: std::cell::RefCell<Vec<u32>> = const { std::cell::RefCell::new(Vec::new()) };
    }
    pub(super) fn record_signal(pid: u32) { SIGNALS.with(|signals| signals.borrow_mut().push(pid)); }
    #[test]
    fn stop_marker_error_never_signals_reaped_children_again_on_drop() {
        let root = temp();
        fs::write(root.join("not-a-directory"), b"file").unwrap();
        let mut service = sleeper("wait", "30");
        service.stop_file = Some(root.join("not-a-directory/stop"));
        let mut stack = Supervisor::start(prepared(vec![service])).unwrap();
        let id = stack.children[0].1.id();
        SIGNALS.with(|signals| signals.borrow_mut().clear());
        assert!(stack.stop().is_err());
        assert!(!Path::new(&format!("/proc/{id}")).exists());
        let attempted = SIGNALS.with(|signals| signals.borrow().len());
        assert!(attempted > 0);
        drop(stack);
        assert_eq!(SIGNALS.with(|signals| signals.borrow().len()), attempted,
            "Drop attempted another group signal after the child had been reaped");
        fs::remove_dir_all(root).unwrap();
    }
    #[test]
    fn directory_stop_marker_reports_error_and_explicit_retry_never_signals_reaped_child() {
        let root = temp();
        let marker = root.join("stop");
        let mut service = sleeper("wait", "30");
        service.stop_file = Some(marker.clone());
        let mut stack = Supervisor::start(prepared(vec![service])).unwrap();
        fs::create_dir(&marker).unwrap();
        SIGNALS.with(|signals| signals.borrow_mut().clear());
        let result = stack.stop();
        let attempted = SIGNALS.with(|signals| signals.borrow().len());
        assert!(result.is_err(), "directory was accepted as a regular stop marker");
        assert!(stack.children.is_empty(), "reaped child remained signalable");
        assert!(stack.health().unwrap().iter().all(|child| !child.running));
        stack.stop().unwrap();
        drop(stack);
        assert_eq!(SIGNALS.with(|signals| signals.borrow().len()), attempted);
        fs::remove_dir_all(root).unwrap();
    }
    #[test]
    fn synthetic_pico_preflight_rejects_invalid_calibration() {
        let root = temp();
        let mut stack = runtime_fixture(&root);
        fs::copy("/bin/sleep", root.join("bin/mocap-service")).unwrap();
        let mut config = mocap_service::v2::fixture_config();
        config.calibration.hash = "invalid".into();
        fs::write(root.join("pico.json"), serde_json::to_vec(&config).unwrap()).unwrap();
        stack.services.clear();
        stack.services.insert(
            "mocap".into(),
            Service {
                program: "mocap-service".into(),
                args: vec![
                    "receive-v2".into(),
                    "--config".into(),
                    "pico.json".into(),
                    "--token-file".into(),
                    "key".into(),
                ],
                depends_on: vec![],
                readiness: None,
            },
        );
        assert!(
            stack.preflight(&root, Path::new("bin")).is_err(),
            "bad calibration accepted before spawn"
        );
        fs::remove_dir_all(root).unwrap();
    }

    #[test]
    fn stop_request_during_startup_rolls_back_without_waiting_for_readiness_timeout() {
        let mut service = sleeper("blocked", "30");
        service.tcp = Some("127.0.0.1:9".parse().unwrap());
        let mut polls = 0;
        let at = Instant::now();
        let result = Supervisor::start_until(prepared(vec![service]), || {
            polls += 1;
            polls > 1
        });
        assert!(result.is_err());
        assert!(at.elapsed() < Duration::from_millis(150));
    }
    #[test]
    fn lock_prevents_second_owner_and_release_change_while_running() {
        let dir = temp();
        let lock = StateLock::acquire(&dir).unwrap();
        assert!(StateLock::acquire(&dir).is_err());
        assert!(activate(&dir, "new").is_err());
        drop(lock);
        assert!(StateLock::acquire(&dir).is_ok());
        fs::remove_dir_all(dir).unwrap();
    }
    #[test]
    fn raw_binary_execution_keys_are_supported(){let root=temp();let stack=runtime_fixture(&root);fs::write(root.join("key"),[255u8;32]).unwrap();assert!(stack.preflight(&root,Path::new("bin")).is_ok());fs::remove_dir_all(root).unwrap();}

}

// Local synthetic software stack supervisor. No PID registry is used to signal children.
use crate::{identifier, relative, MAX_CONFIG_BYTES};
use serde::{Deserialize, Serialize};
use std::{
    collections::{BTreeMap, BTreeSet},
    fs::{self, File, OpenOptions},
    io::{Read, Write},
    net::{SocketAddr, TcpStream},
    os::{
        fd::AsRawFd,
        unix::{
            fs::{OpenOptionsExt, PermissionsExt},
            process::CommandExt,
        },
    },
    path::{Path, PathBuf},
    process::{Child, Command, Stdio},
    sync::atomic::{AtomicBool, Ordering},
    thread,
    time::{Duration, Instant, SystemTime, UNIX_EPOCH},
};
fn err(e: impl std::fmt::Display) -> String {
    e.to_string()
}
fn read(path: &Path, limit: usize) -> Result<String, String> {
    let f = File::open(path).map_err(err)?;
    if !f.metadata().map_err(err)?.is_file() {
        return Err("not a regular file".into());
    }
    let mut s = String::new();
    f.take((limit + 1) as u64)
        .read_to_string(&mut s)
        .map_err(err)?;
    if s.len() > limit {
        return Err("file exceeds size limit".into());
    }
    Ok(s)
}
fn read_bytes(path:&Path,limit:usize)->Result<Vec<u8>,String>{let f=File::open(path).map_err(err)?;if !f.metadata().map_err(err)?.is_file(){return Err("not a regular secret file".into())}let mut b=vec![];f.take(limit as u64+1).read_to_end(&mut b).map_err(err)?;if b.len()>limit{return Err("secret file exceeds size limit".into())}Ok(b)}

pub use crate::sdk_stack::SdkMode;
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct SoftwareStack {
    pub api_version: String,
    pub kind: String,
    pub name: String,
    pub automatic_motion_resume: bool,
    pub startup_timeout_ms: u64,
    pub stop_timeout_ms: u64,
    pub services: BTreeMap<String, Service>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub sdk_mode: Option<SdkMode>,
}
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct Service {
    pub program: String,
    pub args: Vec<String>,
    pub depends_on: Vec<String>,
    #[serde(default)]
    pub readiness: Option<Readiness>,
}
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Readiness {
    pub tcp: SocketAddr,
}
fn loopback(value: &str) -> bool {
    value
        .parse::<SocketAddr>()
        .is_ok_and(|v| v.ip().is_loopback() && v.port() != 0)
}
fn options(service: &Service) -> Result<BTreeMap<&str, &str>, String> {
    let (start, allowed, required): (usize, &[&str], &[&str]) = match service.program.as_str() {
        "q1-execution-v3" if service.args.first().is_some_and(|s| s == "mock-server") => (
            1,
            &[
                "--bind",
                "--key-file",
                "--principal",
                "--ownership-lock",
                "--model-package",
                "--hardware-profile",
            ],
            &["--key-file", "--ownership-lock"],
        ),
        "mocap-service" => match service.args.first().map(String::as_str) {
            Some("receive-v2") => (
                1,
                &[
                    "--config",
                    "--token-file",
                    "--listen",
                    "--record-dir",
                    "--seconds",
                    "--stop-file",
                ],
                &["--config", "--token-file"],
            ),
            Some("synthetic-v2") => (
                1,
                &[
                    "--config",
                    "--token-file",
                    "--endpoint",
                    "--count",
                    "--interval-ms",
                ],
                &["--config", "--token-file", "--endpoint"],
            ),
            Some("replay-v2") => (
                1,
                &[
                    "--config",
                    "--token-file",
                    "--endpoint",
                    "--record-dir",
                    "--seconds",
                ],
                &["--config", "--token-file", "--endpoint", "--record-dir"],
            ),
            _ => return Err("only receive-v2/synthetic-v2/replay-v2 are allowed".into()),
        },
        "blinkmorph-console" => (
            0,
            &[
                "--config",
                "--listen",
                "--pico-config",
                "--pico-token-file",
                "--mocap-binary",
                "--record-dir",
                "--stop-file",
            ],
            &["--config"],
        ),
        _ => return Err("program/subcommand is outside the synthetic executable allowlist".into()),
    };
    if !(service.args.len() - start).is_multiple_of(2) {
        return Err("each option requires one value".into());
    }
    let mut values = BTreeMap::new();
    for pair in service.args[start..].chunks_exact(2) {
        if !allowed.contains(&pair[0].as_str())
            || pair[1].starts_with('-')
            || pair[1].is_empty()
            || values.insert(pair[0].as_str(), pair[1].as_str()).is_some()
        {
            return Err("unknown, duplicate or invalid option".into());
        }
    }
    if required.iter().any(|f| !values.contains_key(f)) {
        return Err("required option missing".into());
    }
    for flag in ["--bind", "--listen"] {
        if values.get(flag).is_some_and(|v| !loopback(v)) {
            return Err("service must bind loopback".into());
        }
    }
    if values
        .get("--hardware-profile")
        .is_some_and(|v| *v != "mock-hardware")
    {
        return Err("only mock-hardware is allowed".into());
    }
    if let Some(endpoint) = values.get("--endpoint") {
        let uri = endpoint.parse::<http::Uri>().map_err(err)?;
        if uri.scheme_str() != Some("ws")
            || !uri.authority().is_some_and(|a| loopback(a.as_str()))
            || !matches!(uri.path(), "/v2/mocap/synthetic" | "/v2/mocap/replay")
        {
            return Err("offline producer endpoint must be loopback v2 synthetic/replay".into());
        }
        let expected = if service.args[0] == "synthetic-v2" {
            "/v2/mocap/synthetic"
        } else {
            "/v2/mocap/replay"
        };
        if uri.path() != expected {
            return Err("producer source/endpoint mismatch".into());
        }
    }
    for (flag, min, max) in [
        ("--seconds", 1, 86400),
        ("--count", 1, 100000),
        ("--interval-ms", 4, 1000),
    ] {
        if let Some(v) = values.get(flag) {
            let n = v.parse::<u64>().map_err(err)?;
            let max =
                if flag == "--seconds" && service.args.first().is_some_and(|s| s == "replay-v2") {
                    3600
                } else {
                    max
                };
            if n < min || n > max {
                return Err(format!("invalid {flag}"));
            }
        }
    }
    if service.program == "blinkmorph-console" {
        let n = [
            "--pico-config",
            "--pico-token-file",
            "--mocap-binary",
            "--record-dir",
            "--stop-file",
        ]
        .iter()
        .filter(|f| values.contains_key(**f))
        .count();
        if n != 0 && n != 5 {
            return Err("console PICO process options must be supplied together".into());
        }
    }
    Ok(values)
}
impl SoftwareStack {
    fn service_options<'a>(&self, service: &'a Service) -> Result<BTreeMap<&'a str, &'a str>, String> {
        if self.kind == "SdkStack" {
            crate::sdk_stack::options(service, self.sdk_mode.ok_or("SdkStack requires sdkMode")?)
        } else {
            options(service)
        }
    }
    pub fn parse(input: &str) -> Result<Self, String> {
        if input.len() > MAX_CONFIG_BYTES {
            return Err("configuration exceeds 1 MiB".into());
        }
        serde_saphyr::from_str(input).map_err(err)
    }
    pub fn load(path: &Path) -> Result<Self, String> {
        Self::parse(&read(path, MAX_CONFIG_BYTES)?)
    }
    pub fn startup_order(&self) -> Result<Vec<String>, String> {
        if self.api_version != "embodied.edge/v1alpha1"
            || !matches!(self.kind.as_str(), "SoftwareStack" | "SdkStack")
            || (self.kind == "SoftwareStack" && self.sdk_mode.is_some())
            || (self.kind == "SdkStack" && self.sdk_mode.is_none())
            || !identifier(&self.name)
            || self.automatic_motion_resume
            || self.services.is_empty()
            || self.services.len() > 32
            || !(25..=120000).contains(&self.startup_timeout_ms)
            || !(25..=30000).contains(&self.stop_timeout_ms)
        {
            return Err("invalid SoftwareStack schema, bounds, or automatic motion resume".into());
        }
        let mut addresses = BTreeSet::new();
        for (name, s) in &self.services {
            if !identifier(name) || s.depends_on.iter().any(|d| !self.services.contains_key(d)) {
                return Err("invalid service or dependency".into());
            }
            self.service_options(s).map_err(|e| format!("{name}: {e}"))?;
            if let Some(r) = &s.readiness {
                if !r.tcp.ip().is_loopback() || r.tcp.port() == 0 || !addresses.insert(r.tcp) {
                    return Err("invalid or duplicate readiness socket".into());
                }
            }
        }
        let mut remaining: BTreeSet<_> = self.services.keys().cloned().collect();
        let mut order = Vec::new();
        while !remaining.is_empty() {
            let next = remaining
                .iter()
                .find(|n| {
                    self.services[*n]
                        .depends_on
                        .iter()
                        .all(|d| order.contains(d))
                })
                .cloned()
                .ok_or("dependency cycle")?;
            remaining.remove(&next);
            order.push(next);
        }
        Ok(order)
    }
    pub fn preflight(&self, root: &Path, bin_dir: &Path) -> Result<PreparedStack, String> {
        let order = self.startup_order()?;
        let root = root.canonicalize().map_err(err)?;
        let bin_dir = if bin_dir.is_absolute() {
            bin_dir.to_path_buf()
        } else {
            root.join(bin_dir)
        };
        let bin_dir = bin_dir.canonicalize().map_err(err)?;
        let mut services = Vec::new();
        for name in order {
            let s = &self.services[&name];
            let opts = self.service_options(s)?;
            let program = bin_dir
                .join(&s.program)
                .canonicalize()
                .map_err(|e| format!("{name}: missing program: {e}"))?;
            let meta = fs::metadata(&program).map_err(err)?;
            if !program.starts_with(&bin_dir)
                || !meta.is_file()
                || meta.permissions().mode() & 0o111 == 0
            {
                return Err(format!(
                    "{name}: program must be an executable inside bin-dir"
                ));
            }
            if self.kind == "SdkStack" {
                let sdk = crate::sdk_stack::preflight(s, &root, self.sdk_mode.unwrap())?;
                if sdk.protective_exit_ns.is_some_and(|budget| budget >= self.stop_timeout_ms * 1_000_000) {
                    return Err("stack stopTimeoutMs must exceed the approved SDK finite-exit budget".into());
                }
            }
            for flag in [
                "--key-file",
                "--token-file",
                "--pico-token-file",
                "--config",
                "--pico-config",
            ] {
                if self.kind == "SdkStack" {
                    continue;
                }
                if let Some(value) = opts.get(flag) {
                    let path = contained(&root, value, true)?;
                    if flag.contains("config") {
                        let text = read(&path, 65536)?;
                        let json: serde_json::Value = serde_json::from_str(&text).map_err(err)?;
                        let _: serde_json::Value = serde_saphyr::from_str(&text).map_err(err)?;
                        if s.program == "blinkmorph-console" && flag == "--config" {
                            validate_console(&json, &root)?;
                        } else {
                            let config = mocap_service::v2::Config::load(&path)?;
                            if config.native_enabled
                                || config.calibration_status != "synthetic_fixture"
                            {
                                return Err("PICO config must be a synthetic_fixture with native_enabled=false".into());
                            }
                        }
                    } else {
                        let m = fs::symlink_metadata(root.join(value)).map_err(err)?;
                        let secret = read_bytes(&path,4096)?;
                        let valid=if flag=="--key-file"{(32..=4096).contains(&secret.len())}else{
                            std::str::from_utf8(&secret).ok().is_some_and(|s|{let s=s.trim_end_matches(['\r','\n']);(16..=1024).contains(&s.len())&&!s.chars().any(char::is_whitespace)})
                        };
                        if !m.is_file() || m.permissions().mode() & 0o077 != 0 || !valid {
                            return Err(
                                "secret file must be private, regular, and long enough".into()
                            );
                        }
                    }
                }
            }
            if let Some(value) = opts.get("--mocap-binary") {
                let p = contained(&root, value, true)?;
                if p != bin_dir.join("mocap-service").canonicalize().map_err(err)? {
                    return Err("console mocap-binary must be allowlisted mocap-service".into());
                }
            }
            for flag in ["--record-dir", "--ownership-lock", "--stop-file"] {
                if let Some(v) = opts.get(flag) {
                    contained(&root, v, false)?;
                    if flag == "--stop-file" && root.join(v).exists() {
                        return Err(
                            "stop-file already exists; explicitly clear it before a new start"
                                .into(),
                        );
                    }
                    if flag == "--record-dir" && s.args.first().is_some_and(|v| v == "replay-v2") {
                        let p = contained(&root, v, true)?;
                        let _: serde_json::Value =
                            serde_json::from_str(&read(&p.join("manifest.json"), 65536)?)
                                .map_err(err)?;
                    }
                }
            }
            if let Some(r) = &s.readiness {
                if TcpStream::connect_timeout(&r.tcp, Duration::from_millis(40)).is_ok() {
                    return Err(format!("{name}: readiness port already occupied"));
                }
            }
            let mut args = s.args.clone();
            let mut index = 0;
            while index < args.len() {
                if [
                    "--config", "--pico-config", "--key-file", "--token-file", "--pico-token-file",
                    "--mocap-binary", "--record-dir", "--ownership-lock", "--stop-file",
                ].contains(&args[index].as_str()) {
                    let value = args.get_mut(index + 1).ok_or("missing path option value")?;
                    *value = root.join(&*value).to_str().ok_or("non-UTF8 stack path")?.into();
                    index += 2;
                } else {
                    index += 1;
                }
            }
            services.push(PreparedService {
                name,
                program,
                args,
                tcp: s.readiness.as_ref().map(|r| r.tcp),
                stop_file: opts.get("--stop-file").map(|p| root.join(p)),
            });
        }
        Ok(PreparedStack {
            root,
            services,
            startup_timeout: Duration::from_millis(self.startup_timeout_ms),
            stop_timeout: Duration::from_millis(self.stop_timeout_ms),
        })
    }
}
pub(crate) fn contained(root: &Path, value: &str, must_exist: bool) -> Result<PathBuf, String> {
    if !relative(value) {
        return Err(format!("path must be relative to root: {value}"));
    }
    let path = root.join(value);
    let mut nearest = path.as_path();
    while !nearest.exists() {
        if must_exist {
            return Err(format!("missing path: {value}"));
        }
        nearest = nearest.parent().ok_or("missing parent")?;
    }
    let canonical = nearest.canonicalize().map_err(err)?;
    if !canonical.starts_with(root) {
        return Err(format!("path escapes stack root: {value}"));
    }
    if must_exist {
        Ok(canonical)
    } else {
        Ok(path)
    }
}
fn validate_console(v: &serde_json::Value, root: &Path) -> Result<(), String> {
    let _: ConsoleConfig = serde_json::from_value(v.clone()).map_err(err)?;
    if v["environment"] != "mock"
        || v["hardware_profile"] != "mock-hardware"
        || v["principal"].as_str().is_none_or(str::is_empty)
        || !v["runtime"].as_str().is_some_and(loopback)
        || v.get("pico_state")
            .is_some_and(|x| !x.is_null() && !x.as_str().is_some_and(loopback))
    {
        return Err(
            "console config requires mock environment/hardware and loopback runtime/PICO".into(),
        );
    }
    for flag in ["package", "key_file"] {
        let value = v[flag].as_str().ok_or("console package/key_file missing")?;
        let p = contained(root, value, true)?;
        if flag == "package" {
            if !p.is_dir() {
                return Err("console package must be directory".into());
            }
            validate_package(&p)?;
        } else {
            let meta = fs::symlink_metadata(root.join(value)).map_err(err)?;
            if !meta.is_file()
                || meta.permissions().mode() & 0o077 != 0
                || read_bytes(&p, 4096)?.len() < 32
            {
                return Err("console key requires private regular file >=32 bytes".into());
            }
        }
    }
    Ok(())
}
pub struct PreparedStack {
    root: PathBuf,
    services: Vec<PreparedService>,
    startup_timeout: Duration,
    stop_timeout: Duration,
}
struct PreparedService {
    name: String,
    program: PathBuf,
    args: Vec<String>,
    tcp: Option<SocketAddr>,
    stop_file: Option<PathBuf>,
}
#[derive(Clone, Serialize)]
pub struct ProcessHealth {
    pub service: String,
    pub pid: u32,
    pub running: bool,
    pub exit_code: Option<i32>,
}
pub struct Supervisor {
    children: Vec<(PreparedService, Child)>,
    stop_timeout: Duration,
    finished: Vec<ProcessHealth>,
}
impl Supervisor {
    pub fn start(prepared: PreparedStack) -> Result<Self, String> {
        Self::start_until(prepared, || false)
    }
    fn start_until(
        prepared: PreparedStack,
        mut cancelled: impl FnMut() -> bool,
    ) -> Result<Self, String> {
        let mut this = Self {
            children: Vec::new(),
            stop_timeout: prepared.stop_timeout,
            finished: Vec::new(),
        };
        for service in prepared.services {
            if cancelled() {
                return Err("stop requested during startup".into());
            }
            let child = Command::new(&service.program)
                .args(&service.args)
                .current_dir(&prepared.root)
                .process_group(0)
                .stdin(Stdio::null())
                .stdout(Stdio::inherit())
                .stderr(Stdio::inherit())
                .spawn()
                .map_err(|e| format!("{} spawn: {e}", service.name))?;
            this.children.push((service, child));
            let until = Instant::now() + prepared.startup_timeout;
            loop {
                if cancelled() {
                    return Err("stop requested during startup".into());
                }
                let health = this.health()?;
                if health.iter().any(|h| !h.running) {
                    return Err("service exited during startup; owned children stopped".into());
                }
                let service = &this.children.last().unwrap().0;
                let ready = match service.tcp {
                    Some(addr) => {
                        TcpStream::connect_timeout(&addr, Duration::from_millis(30)).is_ok()
                    }
                    None => true,
                };
                if ready {
                    break;
                }
                if Instant::now() >= until {
                    return Err(format!("{} readiness timeout", service.name));
                }
                thread::sleep(Duration::from_millis(20));
            }
            thread::sleep(Duration::from_millis(25));
            if this.health()?.iter().any(|h| !h.running) {
                return Err("service exited during startup".into());
            }
        }
        Ok(this)
    }
    pub fn health(&mut self) -> Result<Vec<ProcessHealth>, String> {
        let mut health = self.finished.clone();
        for (service, child) in &mut self.children {
            let status = peek(child).map_err(err)?;
            health.push(ProcessHealth {
                service: service.name.clone(),
                pid: child.id(),
                running: status.is_none(),
                exit_code: status.and_then(|status| status.code()),
            });
        }
        Ok(health)
    }
    fn archive(&mut self, index: usize, exit_code: Option<i32>) {
        let (service, child) = self.children.remove(index);
        self.finished.push(ProcessHealth {
            service: service.name,
            pid: child.id(),
            running: false,
            exit_code,
        });
    }
    fn reap(&mut self, index: usize, errors: &mut Vec<String>) {
        match self.children[index].1.wait() {
            Ok(status) => self.archive(index, status.code()),
            Err(error) => {
                let ownership_lost = error.raw_os_error() == Some(libc::ECHILD);
                errors.push(err(error));
                if ownership_lost {
                    self.archive(index, None);
                }
            }
        }
    }
    pub fn stop(&mut self) -> Result<(), String> {
        let mut errors = Vec::new();
        let until = Instant::now() + self.stop_timeout;
        // Only unreaped children remain in this collection. Archive each child
        // immediately after wait succeeds, independently of other stop errors.
        for index in (0..self.children.len()).rev() {
            let (service, child) = &mut self.children[index];
            match peek(child) {
                Ok(Some(_)) => {
                    signal(child, libc::SIGKILL, &mut errors);
                    self.reap(index, &mut errors);
                    continue;
                }
                Ok(None) => {}
                Err(error) => {
                    let ownership_lost = error.raw_os_error() == Some(libc::ECHILD);
                    errors.push(err(error));
                    if ownership_lost {
                        self.archive(index, None);
                    }
                    continue;
                }
            }
            if let Some(path) = &service.stop_file {
                if let Err(error) = OpenOptions::new()
                    .write(true)
                    .create_new(true)
                    .mode(0o600)
                    .open(path)
                {
                    let existing_marker = error.kind() == std::io::ErrorKind::AlreadyExists
                        && fs::symlink_metadata(path).is_ok_and(|metadata| metadata.is_file());
                    if !existing_marker {
                        errors.push(err(error));
                    }
                }
            } else {
                signal(child, libc::SIGINT, &mut errors);
            }
            loop {
                match peek(child) {
                    Ok(None) if Instant::now() < until => thread::sleep(Duration::from_millis(10)),
                    Ok(_) => {
                        // WNOWAIT pins the leader until group cleanup completes.
                        signal(child, libc::SIGKILL, &mut errors);
                        self.reap(index, &mut errors);
                        break;
                    }
                    Err(error) => {
                        let ownership_lost = error.raw_os_error() == Some(libc::ECHILD);
                        errors.push(err(error));
                        if ownership_lost {
                            self.archive(index, None);
                        }
                        break;
                    }
                }
            }
        }
        if errors.is_empty() {
            Ok(())
        } else {
            Err(errors.join("; "))
        }
    }
}
fn peek(child: &mut Child) -> std::io::Result<Option<std::process::ExitStatus>> {
    use std::os::unix::process::ExitStatusExt;
    let mut info: libc::siginfo_t = unsafe { std::mem::zeroed() };
    let result = unsafe {
        libc::waitid(
            libc::P_PID,
            child.id(),
            &mut info,
            libc::WEXITED | libc::WNOHANG | libc::WNOWAIT,
        )
    };
    if result != 0 {
        let e = std::io::Error::last_os_error();
        return Err(e);
    }
    if unsafe { info.si_pid() } == 0 {
        return Ok(None);
    }
    let code = unsafe { info.si_status() };
    let raw = if info.si_code == libc::CLD_EXITED {
        code << 8
    } else {
        code | if info.si_code == libc::CLD_DUMPED {
            0x80
        } else {
            0
        }
    };
    Ok(Some(std::process::ExitStatus::from_raw(raw)))
}
fn signal(child: &mut Child, sig: i32, errors: &mut Vec<String>) {
    #[cfg(test)]
    tests::record_signal(child.id());
    // Only children created as leaders by this Supervisor reach here. waitid
    // with WNOWAIT preserves PID ownership until all group signalling finishes.
    if unsafe { libc::kill(-(child.id() as i32), sig) } != 0 {
        let e = std::io::Error::last_os_error();
        if e.raw_os_error() != Some(libc::ESRCH) {
            errors.push(err(e));
        }
    }
}
impl Drop for Supervisor {
    fn drop(&mut self) {
        let _ = self.stop();
    }
}
pub struct StateLock {
    file: File,
    pub dir: PathBuf,
}
impl StateLock {
    pub fn acquire(dir: &Path) -> Result<Self, String> {
        if !dir.exists() {
            fs::create_dir_all(dir).map_err(err)?;
            fs::set_permissions(dir, fs::Permissions::from_mode(0o700)).map_err(err)?;
        }
        let meta = fs::symlink_metadata(dir).map_err(err)?;
        if !meta.is_dir() || meta.permissions().mode() & 0o077 != 0 {
            return Err("state-dir must be a private non-symlink directory (0700)".into());
        }
        let file = OpenOptions::new()
            .read(true)
            .write(true)
            .create(true)
            .mode(0o600)
            .custom_flags(libc::O_NOFOLLOW | libc::O_CLOEXEC)
            .open(dir.join("owner.lock"))
            .map_err(err)?;
        if unsafe { libc::flock(file.as_raw_fd(), libc::LOCK_EX | libc::LOCK_NB) } != 0 {
            return Err("stack is running or another lifecycle operation owns state-dir".into());
        }
        Ok(Self {
            file,
            dir: dir.to_path_buf(),
        })
    }
}
impl Drop for StateLock {
    fn drop(&mut self) {
        unsafe {
            libc::flock(self.file.as_raw_fd(), libc::LOCK_UN);
        }
    }
}
fn atomic_json(path: &Path, value: &impl Serialize) -> Result<(), String> {
    let tmp = path.with_extension(format!("tmp-{}", std::process::id()));
    let mut f = OpenOptions::new()
        .write(true)
        .create_new(true)
        .mode(0o600)
        .open(&tmp)
        .map_err(err)?;
    let result = (|| {
        f.write_all(&serde_json::to_vec_pretty(value).map_err(err)?)
            .map_err(err)?;
        f.sync_all().map_err(err)?;
        fs::rename(&tmp, path).map_err(err)
    })();
    if result.is_err() {
        let _ = fs::remove_file(tmp);
    }
    result
}
fn remove_if_exists(path: &Path) -> Result<(), String> {
    match fs::remove_file(path) {
        Ok(()) => Ok(()),
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => Ok(()),
        Err(e) => Err(err(e)),
    }
}
static SHUTDOWN: AtomicBool = AtomicBool::new(false);
extern "C" fn shutdown_signal(_: i32) {
    SHUTDOWN.store(true, Ordering::Relaxed);
}
#[derive(Serialize)]
struct HealthReport {
    running: bool,
    updated_unix_ms: u128,
    automatic_motion_resume: bool,
    processes: Vec<ProcessHealth>,
    reason: String,
}
fn now() -> u128 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default()
        .as_millis()
}
pub fn run(
    stack: &SoftwareStack,
    root: &Path,
    bin_dir: &Path,
    state_dir: &Path,
) -> Result<(), String> {
    let lock = StateLock::acquire(state_dir)?;
    run_locked(stack, root, bin_dir, lock)
}
fn run_locked(
    stack: &SoftwareStack,
    root: &Path,
    bin_dir: &Path,
    lock: StateLock,
) -> Result<(), String> {
    remove_if_exists(&lock.dir.join("stop.request"))?;
    SHUTDOWN.store(false, Ordering::Relaxed);
    unsafe {
        libc::signal(libc::SIGINT, shutdown_signal as libc::sighandler_t);
        libc::signal(libc::SIGTERM, shutdown_signal as libc::sighandler_t);
    }
    let prepared = stack.preflight(root, bin_dir)?;
    let mut supervisor = match Supervisor::start_until(prepared, || {
        SHUTDOWN.load(Ordering::Relaxed) || lock.dir.join("stop.request").exists()
    }) {
        Ok(s) => s,
        Err(e) => {
            atomic_json(
                &lock.dir.join("health.json"),
                &HealthReport {
                    running: false,
                    updated_unix_ms: now(),
                    automatic_motion_resume: false,
                    processes: vec![],
                    reason: e.clone(),
                },
            )?;
            return Err(e);
        }
    };
    let result = (|| loop {
        let health = supervisor.health()?;
        let failed = health.iter().any(|h| !h.running);
        atomic_json(
            &lock.dir.join("health.json"),
            &HealthReport {
                running: !failed,
                updated_unix_ms: now(),
                automatic_motion_resume: false,
                processes: health,
                reason: if failed {
                    "child_exit".into()
                } else {
                    "running_unarmed_by_default".into()
                },
            },
        )?;
        if failed {
            return Err("child exited; stopping entire owned stack without restart".into());
        }
        if SHUTDOWN.load(Ordering::Relaxed) || lock.dir.join("stop.request").exists() {
            return Ok(());
        }
        thread::sleep(Duration::from_millis(50));
    })();
    let stop = supervisor.stop();
    atomic_json(
        &lock.dir.join("health.json"),
        &HealthReport {
            running: false,
            updated_unix_ms: now(),
            automatic_motion_resume: false,
            processes: supervisor.health()?,
            reason: result
                .as_ref()
                .err()
                .cloned()
                .unwrap_or_else(|| "stopped; new motion authorization required".into()),
        },
    )?;
    remove_if_exists(&lock.dir.join("stop.request"))?;
    result.and(stop)
}
pub fn status(state_dir: &Path) -> Result<serde_json::Value, String> {
    let locked = match StateLock::acquire(state_dir) {
        Ok(_) => false,
        Err(e) if e.contains("stack is running") => true,
        Err(e) => return Err(e),
    };
    let mut value = match read(&state_dir.join("health.json"), MAX_CONFIG_BYTES) {
        Ok(s) => serde_json::from_str::<serde_json::Value>(&s).map_err(err)?,
        Err(_) => serde_json::json!({"running":false,"reason":"never_started"}),
    };
    let fresh = value["updated_unix_ms"]
        .as_u64()
        .is_some_and(|t| now().saturating_sub(t as u128) < 2000);
    value["owner_lock_held"] = locked.into();
    value["health_fresh"] = (locked && fresh).into();
    if !locked {
        value["running"] = false.into()
    } else if !fresh {
        value["running"] = serde_json::Value::Null;
        value["reason"] = "owner present but health unavailable or stale".into()
    }
    Ok(value)
}
pub fn request_stop(state_dir: &Path, timeout: Duration) -> Result<(), String> {
    match StateLock::acquire(state_dir) {
        Ok(_) => return Ok(()),
        Err(e) if e.contains("stack is running") => {}
        Err(e) => return Err(e),
    }
    let path = state_dir.join("stop.request");
    OpenOptions::new()
        .create(true)
        .truncate(true)
        .write(true)
        .mode(0o600)
        .custom_flags(libc::O_NOFOLLOW)
        .open(path)
        .map_err(err)?;
    let until = Instant::now() + timeout;
    loop {
        if StateLock::acquire(state_dir).is_ok() {
            return Ok(());
        }
        if Instant::now() >= until {
            return Err("supervisor stop timed out; no process signalled by PID".into());
        }
        thread::sleep(Duration::from_millis(25));
    }
}
#[derive(Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
struct Release {
    stack: SoftwareStack,
    root: PathBuf,
    bin_dir: PathBuf,
    fingerprints: BTreeMap<PathBuf, String>,
}
#[derive(Default, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
struct Selection {
    active: Option<String>,
    previous: Option<String>,
}
fn selection(dir: &Path) -> Result<Selection, String> {
    match read(&dir.join("selection.json"), 65536) {
        Ok(s) => serde_json::from_str(&s).map_err(err),
        Err(_) if !dir.join("selection.json").exists() => Ok(Selection::default()),
        Err(e) => Err(e),
    }
}
fn release(dir: &Path, name: &str) -> Result<Release, String> {
    if !identifier(name) {
        return Err("invalid release name".into());
    }
    let release: Release = serde_json::from_str(&read(
        &dir.join("releases").join(format!("{name}.json")),
        MAX_CONFIG_BYTES,
    )?)
    .map_err(err)?;
    for (path, digest) in &release.fingerprints {
        if hash_file(path)? != *digest {
            return Err(format!(
                "staged release content changed: {}",
                path.display()
            ));
        }
    }
    Ok(release)
}
pub fn stage(
    stack: SoftwareStack,
    root: &Path,
    bin_dir: &Path,
    state_dir: &Path,
    name: &str,
) -> Result<(), String> {
    let _lock = StateLock::acquire(state_dir)?;
    if !identifier(name) {
        return Err("invalid release name".into());
    }
    stack.preflight(root, bin_dir)?;
    let root = root.canonicalize().map_err(err)?;
    let bin_dir = if bin_dir.is_absolute() {
        bin_dir.to_path_buf()
    } else {
        root.join(bin_dir)
    }
    .canonicalize()
    .map_err(err)?;
    let fingerprints = fingerprints(&stack, &root, &bin_dir)?;
    let directory = state_dir.join("releases");
    fs::create_dir_all(&directory).map_err(err)?;
    let mut file = OpenOptions::new()
        .create_new(true)
        .write(true)
        .mode(0o600)
        .open(directory.join(format!("{name}.json")))
        .map_err(err)?;
    file.write_all(
        &serde_json::to_vec_pretty(&Release {
            stack,
            root,
            bin_dir,
            fingerprints,
        })
        .map_err(err)?,
    )
    .map_err(err)?;
    file.sync_all().map_err(err)
}
pub fn activate(state_dir: &Path, name: &str) -> Result<(), String> {
    let _lock = StateLock::acquire(state_dir)?;
    let release = release(state_dir, name)?;
    release.stack.preflight(&release.root, &release.bin_dir)?;
    let mut selected = selection(state_dir)?;
    if selected.active.as_deref() != Some(name) {
        selected.previous = selected.active;
        selected.active = Some(name.into());
        atomic_json(&state_dir.join("selection.json"), &selected)?
    }
    Ok(())
}
pub fn revert(state_dir: &Path) -> Result<(), String> {
    let _lock = StateLock::acquire(state_dir)?;
    let mut selected = selection(state_dir)?;
    let old = selected.previous.clone().ok_or("no previous release")?;
    let release = release(state_dir, &old)?;
    release.stack.preflight(&release.root, &release.bin_dir)?;
    selected.previous = selected.active;
    selected.active = Some(old);
    atomic_json(&state_dir.join("selection.json"), &selected)
}
pub fn run_active(state_dir: &Path) -> Result<(), String> {
    let lock = StateLock::acquire(state_dir)?;
    let name = selection(state_dir)?.active.ok_or("no active release")?;
    let r = release(state_dir, &name)?;
    run_locked(&r.stack, &r.root, &r.bin_dir, lock)
}
fn approved_blinkmorph_iteration(digest: &str) -> Result<u64, String> {
    match digest {
        "85e91489dc1308a6066ab80441b389f395ccc8f200f03c88d007af610b820323" => Ok(5000),
        "16b375b0e98f3f807b3ceeb55456e30b274110e564fd88e39ac2429757ee8156" => Ok(6000),
        _ => Err("unapproved model bundle manifest".into()),
    }
}
fn blinkmorph_resource_identity(
    digest: &str,
    metadata: &serde_json::Value,
) -> Result<String, String> {
    let iteration = approved_blinkmorph_iteration(digest)?;
    if metadata["iteration"] != iteration
        || metadata["goal_version"] != 2
        || metadata["kp_goal_version"] != 10
        || metadata["goal_anchor"] != "reference"
        || metadata["human_interface"] != true
        || metadata["robot"]["robot"] != "q1"
    {
        return Err("incompatible BlinkMorph Q1 metadata".into());
    }
    Ok(format!("q1-blinkmorph-{iteration}-{}", &digest[..16]))
}
fn validate_package(package: &Path) -> Result<(), String> {
    use sha2::{Digest, Sha256};
    let release = if package.join("release.json").exists() {
        Some(
            serde_json::from_str::<ResourceManifest>(&read(
                &package.join("release.json"),
                MAX_CONFIG_BYTES,
            )?)
            .map_err(err)?,
        )
    } else {
        None
    };
    let bundle = if release.is_some() {
        contained(package, "bundle", true)?
    } else {
        package.to_path_buf()
    };
    let manifest = read(&bundle.join("SHA256SUMS_ALL"), MAX_CONFIG_BYTES)?;
    let digest = format!("{:x}", Sha256::digest(manifest.as_bytes()));
    approved_blinkmorph_iteration(&digest)?;
    let mut files = BTreeSet::new();
    for line in manifest.lines() {
        let (expected, name) = line.split_once(' ').ok_or("invalid digest entry")?;
        let name = name.trim().strip_prefix("./").unwrap_or(name.trim());
        if !files.insert(name) {
            return Err("duplicate model manifest entry".into());
        }
        let path = contained(&bundle, name, true)?;
        if !path.is_file() || hash_file(&path)? != expected {
            return Err(format!("model digest mismatch: {name}"));
        }
    }
    if !files.contains("model/q1/q1.json") || !files.contains("model/q1/policy.onnx") {
        return Err("Q1 model identity missing".into());
    }
    let metadata: serde_json::Value = serde_json::from_str(&read(
        &contained(&bundle, "model/q1/q1.json", true)?,
        MAX_CONFIG_BYTES,
    )?)
    .map_err(err)?;
    let identity = blinkmorph_resource_identity(&digest, &metadata)?;
    if let Some(release) = release {
        let mut expected: BTreeMap<String, String> = manifest
            .lines()
            .map(|line| {
                let (sha, name) = line.split_once(' ').unwrap();
                (name.trim().trim_start_matches("./").into(), sha.into())
            })
            .collect();
        expected.insert("SHA256SUMS_ALL".into(), digest.clone());
        if release.schema != "embodied.policy.release/v1"
            || release.release_id != identity
            || release.family != "blinkmorph"
            || release.robot != "q1"
            || release.adapter_revision != 1
            || release.source_manifest_sha256 != digest
            || release.hardware_qualified
            || release.files != expected
            || Some(&release.model_sha256) != expected.get("model/q1/policy.onnx")
            || Some(&release.metadata_sha256) != expected.get("model/q1/q1.json")
        {
            return Err("unapproved or changed immutable resource manifest".into());
        }
    }
    Ok(())
}
fn hash_file(path: &Path) -> Result<String, String> {
    use sha2::{Digest, Sha256};
    let mut f = File::open(path).map_err(err)?;
    let mut h = Sha256::new();
    let mut chunk = [0u8; 65536];
    loop {
        let n = f.read(&mut chunk).map_err(err)?;
        if n == 0 {
            break;
        }
        h.update(&chunk[..n]);
    }
    Ok(format!("{:x}", h.finalize()))
}
fn fingerprints(
    stack: &SoftwareStack,
    root: &Path,
    bin_dir: &Path,
) -> Result<BTreeMap<PathBuf, String>, String> {
    let mut files = BTreeSet::new();
    for s in stack.services.values() {
        files.insert(bin_dir.join(&s.program));
        let opts = stack.service_options(s)?;
        for flag in [
            "--config",
            "--pico-config",
            "--key-file",
            "--token-file",
            "--pico-token-file",
            "--mocap-binary",
        ] {
            if let Some(path) = opts.get(flag) {
                files.insert(root.join(path));
            }
        }
        if stack.kind == "SdkStack" {
            files.extend(crate::sdk_stack::preflight(s, root, stack.sdk_mode.unwrap())?.files);
        }
        if s.program == "blinkmorph-console" {
            let json: serde_json::Value =
                serde_json::from_str(&read(&root.join(opts["--config"]), 65536)?).map_err(err)?;
            files.insert(root.join(json["key_file"].as_str().ok_or("missing key_file")?));
            let package = root.join(json["package"].as_str().ok_or("missing package")?);
            if package.join("release.json").exists() {
                files.insert(package.join("release.json"));
            }
        }
    }
    files
        .into_iter()
        .map(|p| Ok((p.clone(), hash_file(&p)?)))
        .collect()
}
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct ResourceManifest {
    schema: String,
    release_id: String,
    family: String,
    robot: String,
    adapter_revision: u32,
    source_manifest_sha256: String,
    model_sha256: String,
    metadata_sha256: String,
    files: BTreeMap<String, String>,
    hardware_qualified: bool,
}
#[allow(dead_code)]
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct ConsoleConfig {
    package: PathBuf,
    runtime: SocketAddr,
    key_file: PathBuf,
    principal: String,
    hardware_profile: String,
    environment: String,
    #[serde(default)]
    pico_state: Option<SocketAddr>,
    #[serde(default)]
    runtime_feedback_file: Option<PathBuf>,
    #[serde(default)]
    journal:Option<PathBuf>,
}
