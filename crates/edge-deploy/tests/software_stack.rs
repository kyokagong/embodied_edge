use std::{
    path::PathBuf,
    process::Command,
    sync::atomic::{AtomicU64, Ordering},
};
static NEXT: AtomicU64 = AtomicU64::new(0);
fn temp() -> PathBuf {
    let p = std::env::temp_dir().join(format!(
        "edge-stack-test-{}-{}",
        std::process::id(),
        NEXT.fetch_add(1, Ordering::Relaxed)
    ));
    std::fs::create_dir_all(&p).unwrap();
    p
}
fn fixture() -> &'static str {
    r#"apiVersion: embodied.edge/v1alpha1
kind: SoftwareStack
name: mock-stack
automaticMotionResume: false
startupTimeoutMs: 1000
stopTimeoutMs: 100
services:
  runtime:
    program: q1-execution-v3
    args: [mock-server, --key-file, key, --ownership-lock, mock.lock, --bind, '127.0.0.1:9733', --hardware-profile, mock-hardware]
    dependsOn: []
    readiness: {tcp: '127.0.0.1:9733'}
  console:
    program: blinkmorph-console
    args: [--config, console.json]
    dependsOn: [runtime]
"#
}
#[test]
fn software_stack_schema_is_separate_and_orders_dependencies() {
    let dir = temp();
    let file = dir.join("stack.yaml");
    std::fs::write(&file, fixture()).unwrap();
    let output = Command::new(env!("CARGO_BIN_EXE_edge-deploy"))
        .args(["stack", "validate"])
        .arg(&file)
        .output()
        .unwrap();
    assert!(
        output.status.success(),
        "{}",
        String::from_utf8_lossy(&output.stderr)
    );
    let value: serde_json::Value = serde_json::from_slice(&output.stdout).unwrap();
    assert_eq!(
        value["startup_order"],
        serde_json::json!(["runtime", "console"])
    );
    for bad in [
        fixture().replace("false", "true"),
        fixture().replace("mock-server", "mock-cycle"),
        fixture().replace("blinkmorph-console", "sh"),
        fixture().replace("dependsOn: []", "dependsOn: [console]"),
        fixture().replace("127.0.0.1:9733", "0.0.0.0:9733"),
        fixture().replace("kind: SoftwareStack", "kind: SoftwareStack\nunknown: true"),
    ] {
        std::fs::write(&file, bad).unwrap();
        assert!(!Command::new(env!("CARGO_BIN_EXE_edge-deploy"))
            .args(["stack", "validate"])
            .arg(&file)
            .output()
            .unwrap()
            .status
            .success());
    }
    std::fs::remove_dir_all(dir).unwrap();
}
