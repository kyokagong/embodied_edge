//! SDK-only deployment checks. Parsing and preflight never create ROS state.
use crate::software_stack::{contained, Service};
use robot_runtime::q1_sdk_entry::{
    preflight_readonly_transport, preflight_sdk_entry, read_local_evidence, SdkEntryConfig,
};
use serde::{Deserialize, Serialize};
use std::{
    collections::{BTreeMap, BTreeSet},
    fs,
    io::Read,
    net::SocketAddr,
    os::unix::fs::{MetadataExt, PermissionsExt},
    path::{Path, PathBuf},
};

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SdkMode {
    Readonly,
    Publisher,
}

pub(crate) fn options(service: &Service, mode: SdkMode) -> Result<BTreeMap<&str, &str>, String> {
    if service.program != "q1-sdk-server" {
        return Err("SdkStack only allows q1-sdk-server".into());
    }
    let mut options = BTreeMap::new();
    let mut args = service.args.iter();
    while let Some(flag) = args.next() {
        if flag == "--enable-publisher" {
            if options.insert(flag.as_str(), "").is_some() {
                return Err("duplicate SDK option".into());
            }
            continue;
        }
        if ![
            "--config",
            "--config-sha256",
            "--seconds",
            "--readonly-bind",
            "--key-file",
            "--principal",
        ]
        .contains(&flag.as_str())
        {
            return Err("unknown SDK server option".into());
        }
        let value = args.next().ok_or("SDK option requires a value")?;
        if value.is_empty()
            || value.starts_with('-')
            || options.insert(flag.as_str(), value.as_str()).is_some()
        {
            return Err("duplicate or invalid SDK option".into());
        }
    }
    if !options.contains_key("--config") {
        return Err("SDK entry configuration is required".into());
    }
    if let Some(digest) = options.get("--config-sha256") {
        if digest.len() != 64 || !digest.bytes().all(|byte| byte.is_ascii_hexdigit()) {
            return Err("SDK config-sha256 must be exactly 64 hexadecimal characters".into());
        }
    } else if mode == SdkMode::Publisher {
        return Err("publisher SdkStack requires a pinned config-sha256".into());
    }
    let enabled = options.contains_key("--enable-publisher");
    if enabled != (mode == SdkMode::Publisher) {
        return Err("sdkMode and explicit --enable-publisher must agree".into());
    }
    if let Some(value) = options.get("--seconds") {
        let seconds = value.parse::<u64>().map_err(|e| e.to_string())?;
        if !(1..=3600).contains(&seconds) {
            return Err("SDK seconds must be 1..3600".into());
        }
    }
    let transport_count = ["--readonly-bind", "--key-file", "--principal"]
        .iter()
        .filter(|flag| options.contains_key(**flag))
        .count();
    if transport_count != 0 && (transport_count != 3 || mode != SdkMode::Readonly) {
        return Err(
            "readonly transport requires bind, key-file and principal, without publisher".into(),
        );
    }
    if mode == SdkMode::Readonly {
        let bind = options
            .get("--readonly-bind")
            .map(|value| value.parse::<SocketAddr>().map_err(|e| e.to_string()))
            .transpose()?;
        if bind.is_some_and(|bind| !bind.ip().is_loopback() || bind.port() == 0) {
            return Err("readonly SDK endpoint must bind loopback with nonzero port".into());
        }
        if service
            .readiness
            .as_ref()
            .is_some_and(|ready| Some(ready.tcp) != bind)
        {
            return Err("readonly SDK readiness must match explicit readonly-bind".into());
        }
    }
    Ok(options)
}

pub(crate) struct EntryPreflight {
    pub files: BTreeSet<PathBuf>,
    pub protective_exit_ns: Option<u64>,
}
fn enabled_path(root: &Path, path: &Path, must_exist: bool) -> Result<PathBuf, String> {
    if !path.is_absolute() {
        return Err(
            "enabled SDK key/approval/audit paths must be absolute beneath stack root".into(),
        );
    }
    let relative = path
        .strip_prefix(root)
        .map_err(|_| "SDK reference escapes stack root")?;
    contained(
        root,
        relative.to_str().ok_or("SDK path must be UTF-8")?,
        must_exist,
    )
}
pub(crate) fn preflight(
    service: &Service,
    root: &Path,
    mode: SdkMode,
) -> Result<EntryPreflight, String> {
    let options = options(service, mode)?;
    let original = root.join(options["--config"]);
    let config_path = contained(root, options["--config"], true)?;
    let metadata = fs::symlink_metadata(&original).map_err(|e| e.to_string())?;
    if !metadata.is_file() || metadata.len() > 65536 {
        return Err(
            "SDK entry config must be a bounded regular file, without a final symlink".into(),
        );
    }
    let bytes = if mode == SdkMode::Publisher {
        if metadata.uid() != 0 || metadata.permissions().mode() & 0o077 != 0 {
            return Err("publisher SDK entry config must be root-owned and private".into());
        }
        read_local_evidence(&original, options["--config-sha256"])?
    } else {
        use sha2::{Digest, Sha256};
        let mut bytes = Vec::new();
        fs::File::open(&original)
            .map_err(|e| e.to_string())?
            .take(65537)
            .read_to_end(&mut bytes)
            .map_err(|e| e.to_string())?;
        if bytes.len() > 65536 {
            return Err("SDK entry config exceeds64KiB".into());
        }
        if options
            .get("--config-sha256")
            .is_some_and(|expected| *expected != format!("{:x}", Sha256::digest(&bytes)))
        {
            return Err("readonly SDK config digest mismatch".into());
        }
        bytes
    };
    let config: SdkEntryConfig = serde_json::from_slice(&bytes).map_err(|e| e.to_string())?;
    let _: serde_json::Value =
        serde_saphyr::from_str(std::str::from_utf8(&bytes).map_err(|e| e.to_string())?)
            .map_err(|e| e.to_string())?;
    let mut files = BTreeSet::from([config_path.clone()]);
    if let Some(bind) = options.get("--readonly-bind") {
        if config.write.is_some() {
            return Err("readonly transport requires an explicit write:null entry".into());
        }
        let original_key = Path::new(options["--key-file"]);
        let key = enabled_path(root, original_key, true)?;
        preflight_readonly_transport(
            bind.parse()
                .map_err(|e: std::net::AddrParseError| e.to_string())?,
            original_key,
            options["--principal"],
        )?;
        files.insert(key);
    }
    if mode == SdkMode::Publisher {
        let write = config
            .write
            .as_ref()
            .ok_or("publisher requires explicit write configuration")?;
        for path in [&write.key_file, &write.approval_file] {
            let resolved = enabled_path(root, path, true)?;
            let metadata = fs::symlink_metadata(path).map_err(|e| e.to_string())?;
            if !metadata.is_file() {
                return Err("SDK key and approval must be regular non-symlink files".into());
            }
            files.insert(resolved);
        }
        enabled_path(root, &write.audit_file, false)?;
        if write.audit_file.exists() {
            return Err("SDK audit path must be a new file".into());
        }
        let bind = write
            .bind
            .parse::<SocketAddr>()
            .map_err(|e| e.to_string())?;
        if !bind.ip().is_loopback() || bind.port() == 0 {
            return Err("SdkStack publisher execution endpoint must bind loopback".into());
        }
        if service
            .readiness
            .as_ref()
            .is_some_and(|ready| ready.tcp != bind)
        {
            return Err("SDK readiness must match configured execution bind".into());
        }
    }
    let validated = preflight_sdk_entry(
        &original,
        options.get("--config-sha256").copied(),
        mode == SdkMode::Publisher,
    )?;
    let protective_exit_ns = validated
        .physical
        .as_ref()
        .map(|physical| physical.qualification.protective_exit_ns);
    Ok(EntryPreflight {
        files,
        protective_exit_ns,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::software_stack::{activate, stage, SoftwareStack};
    use sha2::{Digest, Sha256};
    use std::sync::atomic::{AtomicU64, Ordering};
    static NEXT: AtomicU64 = AtomicU64::new(0);
    fn root() -> PathBuf {
        let root = std::env::temp_dir().join(format!(
            "edge-sdk-preflight-{}-{}",
            std::process::id(),
            NEXT.fetch_add(1, Ordering::Relaxed)
        ));
        fs::create_dir_all(root.join("bin")).unwrap();
        fs::copy("/bin/sleep", root.join("bin/q1-sdk-server")).unwrap();
        root
    }
    fn config() -> serde_json::Value {
        serde_json::json!({"source":{"joint_topic":"/fixture/joints","imu_topic":"/fixture/imu","max_sample_age_ns":50000000,"max_pair_skew_ns":10000000,"max_clock_uncertainty_ns":1000000,"joint_clock":null,"imu_clock":null,"imu_installation":null},"write":null})
    }
    fn install(root: &Path, value: &serde_json::Value) -> String {
        let bytes = serde_json::to_vec(value).unwrap();
        fs::write(root.join("entry.json"), &bytes).unwrap();
        fs::set_permissions(root.join("entry.json"), fs::Permissions::from_mode(0o600)).unwrap();
        format!("{:x}", Sha256::digest(&bytes))
    }
    fn stack(digest: &str) -> SoftwareStack {
        SoftwareStack::parse(&format!(
            r#"apiVersion: embodied.edge/v1alpha1
kind: SdkStack
name: sdk-fixture
sdkMode: readonly
automaticMotionResume: false
startupTimeoutMs: 1000
stopTimeoutMs: 1000
services:
  sdk:
    program: q1-sdk-server
    args: [--config, entry.json, --config-sha256, '{}', --seconds, '10']
    dependsOn: []
"#,
            digest
        ))
        .unwrap()
    }
    #[test]
    fn readonly_preflight_uses_source_validation_and_pins_configuration_without_starting_sdk() {
        let root = root();
        let digest = install(&root, &config());
        let stack = stack(&digest);
        assert!(stack.preflight(&root, Path::new("bin")).is_ok());
        let mut unpinned = stack.clone();
        unpinned.services.get_mut("sdk").unwrap().args.drain(2..4);
        assert!(unpinned.preflight(&root, Path::new("bin")).is_ok());
        let mut invalid = config();
        invalid["source"]["max_sample_age_ns"] = 0.into();
        let digest = install(&root, &invalid);
        assert!(self::stack(&digest)
            .preflight(&root, Path::new("bin"))
            .is_err());
        assert!(
            stack.preflight(&root, Path::new("bin")).is_err(),
            "modified SDK config retained its old pin"
        );
        fs::remove_dir_all(root).unwrap();
    }
    #[test]
    fn readonly_preflight_accepts_normal_permissions_but_rejects_symlink_and_cannot_enable_publisher(
    ) {
        let root = root();
        let digest = install(&root, &config());
        let mut stack = stack(&digest);
        fs::set_permissions(root.join("entry.json"), fs::Permissions::from_mode(0o644)).unwrap();
        assert!(stack.preflight(&root, Path::new("bin")).is_ok());
        fs::set_permissions(root.join("entry.json"), fs::Permissions::from_mode(0o600)).unwrap();
        fs::rename(root.join("entry.json"), root.join("real.json")).unwrap();
        std::os::unix::fs::symlink("real.json", root.join("entry.json")).unwrap();
        assert!(stack.preflight(&root, Path::new("bin")).is_err());
        fs::remove_file(root.join("entry.json")).unwrap();
        fs::rename(root.join("real.json"), root.join("entry.json")).unwrap();
        stack.sdk_mode = Some(SdkMode::Publisher);
        stack
            .services
            .get_mut("sdk")
            .unwrap()
            .args
            .push("--enable-publisher".into());
        assert!(
            stack.preflight(&root, Path::new("bin")).is_err(),
            "read-only entry config enabled a publisher without write evidence"
        );
        fs::remove_dir_all(root).unwrap();
    }
    #[test]
    fn authenticated_readonly_endpoint_is_loopback_complete_and_pins_its_private_key() {
        let root = root().canonicalize().unwrap();
        let digest = install(&root, &config());
        fs::write(root.join("key"), [7u8; 32]).unwrap();
        fs::set_permissions(root.join("key"), fs::Permissions::from_mode(0o600)).unwrap();
        let mut stack = stack(&digest);
        let service = stack.services.get_mut("sdk").unwrap();
        service.args.extend([
            "--readonly-bind".into(),
            "127.0.0.1:9733".into(),
            "--key-file".into(),
            root.join("key").to_str().unwrap().into(),
            "--principal".into(),
            "policy".into(),
        ]);
        service.readiness = Some(crate::software_stack::Readiness {
            tcp: "127.0.0.1:9733".parse().unwrap(),
        });
        assert!(stack.preflight(&root, Path::new("bin")).is_ok());
        let state = root.join("state");
        stage(
            stack.clone(),
            &root,
            Path::new("bin"),
            &state,
            "readonly-network",
        )
        .unwrap();
        fs::write(root.join("key"), [8u8; 32]).unwrap();
        assert!(
            activate(&state, "readonly-network").is_err(),
            "readonly endpoint key changed after staging"
        );
        for (index, value) in [(7, "0.0.0.0:9733"), (7, "127.0.0.1:0"), (11, "")].into_iter() {
            let mut bad = stack.clone();
            bad.services.get_mut("sdk").unwrap().args[index] = value.into();
            assert!(bad.preflight(&root, Path::new("bin")).is_err());
        }
        let mut incomplete = stack.clone();
        incomplete
            .services
            .get_mut("sdk")
            .unwrap()
            .args
            .truncate(10);
        assert!(incomplete.preflight(&root, Path::new("bin")).is_err());
        let mut mismatched = stack.clone();
        mismatched
            .services
            .get_mut("sdk")
            .unwrap()
            .readiness
            .as_mut()
            .unwrap()
            .tcp = "127.0.0.1:9734".parse().unwrap();
        assert!(mismatched.preflight(&root, Path::new("bin")).is_err());
        fs::set_permissions(root.join("key"), fs::Permissions::from_mode(0o644)).unwrap();
        assert!(stack.preflight(&root, Path::new("bin")).is_err());
        fs::remove_dir_all(root).unwrap();
    }
    #[test]
    fn staged_sdk_release_keeps_mode_and_rejects_changes_before_activation() {
        let root = root();
        let digest = install(&root, &config());
        let state = root.join("state");
        let mut stack = stack(&digest);
        stack.services.get_mut("sdk").unwrap().args.drain(2..4);
        stage(stack, &root, Path::new("bin"), &state, "sdk-readonly").unwrap();
        activate(&state, "sdk-readonly").unwrap();
        assert!(!state.join("health.json").exists());
        let mut changed = config();
        changed["source"]["joint_topic"] = "/fixture/other-joints".into();
        install(&root, &changed);
        assert!(activate(&state, "sdk-readonly").is_err());
        fs::remove_dir_all(root).unwrap();
    }
    fn publisher_fixture(root: &Path) -> serde_json::Value {
        let wall = robot_runtime::q1_sdk_source::unix_now_ns().unwrap();
        let hardware = serde_json::json!({"hardware_profile":"sdk-parser-fixture","validation_id":"fixture-only","stop_profile":"fixture-only","direction":([1.;22]),"encoder_zero":([0.;22]),"lower_motor":([-2.;22]),"upper_motor":([2.;22]),"kp":([1.;22]),"kd":([0.1;22]),"max_effort":([10.;22]),"max_velocity":([2.;22]),"max_step_rad":0.1,"max_tracking_error_rad":0.1,"max_tilt_rad":0.2,"max_temperature":80.,"max_observation_age_ns":100,"max_sdk_call_ns":10,"sdk_nonblocking_verified":true,"hardware_watchdog_verified":true});
        let approval = serde_json::json!({"allowed_task_ids":["fixture-task"],"scope":"physical-q1-execution-v3","robot_id":"q1","model_package":"sdk-parser-fixture-header","mode":"motion","evidence_expires_unix_s":wall/1_000_000_000+120,"runtime_validity_ns":1_000_000_000u64,"max_target_age_ns":1_000_000,"max_source_age_ns":1_000_000,"max_operator_lease_ns":1_000_000,"protective_exit_ns":100_000_000,"native_lower":([-1.;22]),"native_upper":([1.;22]),"max_command_delta":([0.;22]),"hardware":hardware});
        let approval = serde_json::to_vec(&approval).unwrap();
        fs::write(root.join("approval.json"), &approval).unwrap();
        fs::set_permissions(
            root.join("approval.json"),
            fs::Permissions::from_mode(0o600),
        )
        .unwrap();
        fs::write(root.join("key"), [7u8; 32]).unwrap();
        fs::set_permissions(root.join("key"), fs::Permissions::from_mode(0o600)).unwrap();
        let clock = serde_json::json!({"source_clock":"fixture-only","evidence_id":"fixture-only","source_to_unix_offset_ns":0,"uncertainty_ns":1,"valid_from_unix_ns":wall-1_000_000_000,"valid_until_unix_ns":wall+60_000_000_000});
        serde_json::json!({"source":{"joint_topic":"/fixture/joints","imu_topic":"/fixture/imu","max_sample_age_ns":100,"max_pair_skew_ns":10,"max_clock_uncertainty_ns":5,"joint_clock":clock,"imu_clock":clock,"imu_installation":{"evidence_id":"fixture-only","frame_id":"fixture-only","pelvis_from_imu":[1.,0.,0.,0.],"project_world_from_imu_world":[1.,0.,0.,0.],"header_stamp_is_measurement_time":true}},"write":{"bind":"127.0.0.1:9733","allow_non_loopback":false,"key_file":root.join("key"),"principal":"fixture-only","command_topic":"/fixture/command","approval_file":root.join("approval.json"),"approval_sha256":format!("{:x}",Sha256::digest(&approval)),"robot_id":"q1","hardware_profile":"sdk-parser-fixture","model_package":"sdk-parser-fixture-header","startup_task_id":"fixture-task","mode":"motion","trusted_source":null,"audit_file":root.join("must-not-create.jsonl"),"audit_max_bytes":1048576,"discovery_settle_ns":100000000,"operational_evidence":{"evidence_id":"fixture-only","valid_until_unix_ns":wall+60_000_000_000,"vendor_mc_released":true,"competing_writers_excluded":true,"hardware_watchdog_confirmed":true},"damping_exit":{"stop_profile":"fixture-only","evidence_id":"fixture-only","confirmed_for_this_hardware":true,"damping":([0.2;22]),"stopped_velocity_rad_s":([0.1;22]),"stable_measurement_ns":20,"minimum_distinct_measurements":3,"permitted_guard_violations":["tilt_limit","temperature_limit","velocity_limits"],"effort_limit_behavior":"fault"}}})
    }
    #[test]
    fn publisher_preflight_checks_local_sdk_evidence_without_creating_audit_or_model_evaluation() {
        if unsafe { libc::geteuid() } != 0 {
            return;
        }
        let root = root().canonicalize().unwrap();
        let config = publisher_fixture(&root);
        let digest = install(&root, &config);
        let mut stack = stack(&digest);
        stack.sdk_mode = Some(SdkMode::Publisher);
        stack
            .services
            .get_mut("sdk")
            .unwrap()
            .args
            .push("--enable-publisher".into());
        assert!(stack.preflight(&root, Path::new("bin")).is_ok());
        assert!(!root.join("must-not-create.jsonl").exists());
        stack.stop_timeout_ms = 100;
        assert!(
            stack.preflight(&root, Path::new("bin")).is_err(),
            "stop budget could cut off the approved finite exit"
        );
        stack.stop_timeout_ms = 1000;
        let state = root.join("state");
        stage(
            stack.clone(),
            &root,
            Path::new("bin"),
            &state,
            "publisher-fixture",
        )
        .unwrap();
        fs::write(root.join("key"), [8u8; 32]).unwrap();
        assert!(
            activate(&state, "publisher-fixture").is_err(),
            "staged SDK key was not pinned"
        );
        let mut invalid = config.clone();
        invalid["write"]["operational_evidence"]["hardware_watchdog_confirmed"] = false.into();
        let digest = install(&root, &invalid);
        stack.services.get_mut("sdk").unwrap().args[3] = digest;
        assert!(
            stack.preflight(&root, Path::new("bin")).is_err(),
            "deployment skipped SDK operational evidence validation"
        );
        assert!(!root.join("must-not-create.jsonl").exists());
        fs::remove_dir_all(root).unwrap();
    }
    #[test]
    fn enabled_references_must_be_absolute_and_cannot_escape_root_or_follow_parent_symlinks() {
        let root = root();
        let root = root.canonicalize().unwrap();
        let outside = root.parent().unwrap().join("outside-sdk-evidence");
        assert!(enabled_path(&root, Path::new("approval.json"), true).is_err());
        assert!(enabled_path(&root, &outside, true).is_err());
        std::os::unix::fs::symlink(root.parent().unwrap(), root.join("escaped")).unwrap();
        assert!(enabled_path(&root, &root.join("escaped/audit.json"), false).is_err());
        assert!(enabled_path(&root, &root.join("new-audit.json"), false).is_ok());
        fs::remove_dir_all(root).unwrap();
    }
}
