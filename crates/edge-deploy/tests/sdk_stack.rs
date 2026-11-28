use std::{
    path::PathBuf,
    process::Command,
    sync::atomic::{AtomicU64, Ordering},
};
static NEXT: AtomicU64 = AtomicU64::new(0);
fn temp() -> PathBuf {
    let path = std::env::temp_dir().join(format!(
        "edge-sdk-schema-{}-{}",
        std::process::id(),
        NEXT.fetch_add(1, Ordering::Relaxed)
    ));
    std::fs::create_dir_all(&path).unwrap();
    path
}
fn fixture() -> String {
    format!(
        r#"apiVersion: embodied.edge/v1alpha1
kind: SdkStack
name: q1-sdk-readonly
sdkMode: readonly
automaticMotionResume: false
startupTimeoutMs: 1000
stopTimeoutMs: 1000
services:
  sdk:
    program: q1-sdk-server
    args: [--config, sdk-entry.json, --config-sha256, '{}', --seconds, '3600']
    dependsOn: []
"#,
        "0".repeat(64)
    )
}
#[test]
fn sdk_stack_requires_explicit_mode_and_isolated_program_allowlist() {
    let root = temp();
    let file = root.join("stack.yaml");
    std::fs::write(&file, fixture()).unwrap();
    let validate = || {
        Command::new(env!("CARGO_BIN_EXE_edge-deploy"))
            .args(["stack", "validate"])
            .arg(&file)
            .output()
            .unwrap()
    };
    let result = validate();
    assert!(
        result.status.success(),
        "{}",
        String::from_utf8_lossy(&result.stderr)
    );
    for bad in [
        fixture().replace("sdkMode: readonly\n", ""),
        fixture().replace("readonly", "unknown"),
        fixture().replace("kind: SdkStack", "kind: SoftwareStack"),
        fixture().replace("q1-sdk-server", "mocap-service"),
        fixture().replace("--seconds, '3600'", "--enable-publisher"),
        fixture().replace("--seconds, '3600'", "--config-sha256, duplicate"),
        fixture().replace(&"0".repeat(64), "untrusted"),
        fixture().replace("dependsOn: []", "dependsOn: [sdk]"),
    ] {
        std::fs::write(&file, bad).unwrap();
        assert!(!validate().status.success());
    }
    let no_pin = fixture().replace(&format!(", --config-sha256, '{}'", "0".repeat(64)), "");
    std::fs::write(&file, no_pin).unwrap();
    assert!(validate().status.success());
    let publisher = fixture()
        .replace("sdkMode: readonly", "sdkMode: publisher")
        .replace("--seconds, '3600'", "--enable-publisher");
    std::fs::write(&file, publisher).unwrap();
    assert!(validate().status.success());
    std::fs::remove_dir_all(root).unwrap();
}
