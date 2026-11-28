use edge_deploy::Deployment;
const DESIGN: &str = include_str!("../../../config/deployments/examples/platform.plan.yaml");

#[test]
fn design_topology_and_optional_policy_routes_are_checked_without_hardware() {
    let d = Deployment::parse(DESIGN).unwrap();
    let order = d.startup_order().unwrap();
    let pos = |s| order.iter().position(|n| n == s).unwrap();
    assert!(pos("runtime") < pos("policy"));
    assert!(pos("policy") < pos("control"));
    assert!(pos("control") < pos("console"));
    let plan = d.plan(std::path::Path::new("/nonexistent"));
    assert!(!plan.executable);
    assert!(plan.blockers.iter().any(|s| s.contains("design")));
    assert!(plan.blockers.iter().any(|s| s.contains("provider")));
}

#[test]
fn malformed_configuration_cannot_silently_override_or_invent_keys() {
    for yaml in [
        DESIGN.replacen(
            "kind: DeploymentPlan",
            "kind: DeploymentPlan\nkind: Other",
            1,
        ),
        DESIGN.replacen("required: true", "required: true\n    requird: true", 1),
    ] {
        assert!(Deployment::parse(&yaml).is_err());
    }
    assert!(Deployment::parse(&"a".repeat(1_048_577)).is_err());
}

#[test]
fn topology_rejects_cycles_bad_endpoints_cross_host_sockets_and_contracts() {
    for yaml in [
        DESIGN.replacen("dependsOn: []", "dependsOn: [policy]", 1),
        DESIGN.replacen("to: runtime.state", "to: runtime.missing", 1),
        DESIGN.replacen("to: runtime.state", "to: missing.state", 1),
        DESIGN.replacen("from: policy", "from: mocap_capture", 1),
        DESIGN.replacen("codec: protobuf", "codec: json", 1),
        DESIGN.replacen(
            "protocol: embodied.robot.state/v1\n    codec:",
            "protocol: wrong/v1\n    codec:",
            1,
        ),
    ] {
        assert!(Deployment::parse(&yaml)
            .unwrap()
            .validate_topology()
            .is_err());
    }
}

#[test]
fn highlevel_robot_needs_no_policy_service_or_model() {
    let d = Deployment::parse(include_str!(
        "../../../config/deployments/examples/native-high.plan.yaml"
    ))
    .unwrap();
    d.validate_topology().unwrap();
    assert_eq!(
        d.startup_order().unwrap(),
        vec!["runtime", "control", "console"]
    );
}

#[test]
fn cli_reports_blockers_and_rejects_invalid_topology_with_nonzero_exit() {
    let cli = env!("CARGO_BIN_EXE_edge-deploy");
    let base = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let valid = std::process::Command::new(cli)
        .args(["validate", "config/deployments/examples/platform.plan.yaml"])
        .current_dir(&base)
        .output()
        .unwrap();
    assert!(
        valid.status.success(),
        "{}",
        String::from_utf8_lossy(&valid.stderr)
    );
    let blocked = std::process::Command::new(cli)
        .args([
            "plan",
            "config/deployments/examples/platform.plan.yaml",
            "--root",
            ".",
        ])
        .current_dir(&base)
        .output()
        .unwrap();
    assert!(!blocked.status.success());
    let report: serde_json::Value = serde_json::from_slice(&blocked.stdout).unwrap();
    assert_eq!(report["executable"], false);
}

#[test]
fn tunnel_must_match_consumer_host_and_receiver_socket() {
    for yaml in [
        DESIGN.replace("clientHost: operator", "clientHost: robot"),
        DESIGN.replace("remoteBind: 127.0.0.1:8781", "remoteBind: 127.0.0.1:8782"),
    ] {
        assert!(Deployment::parse(&yaml)
            .unwrap()
            .validate_topology()
            .is_err());
    }
}

#[test]
fn endpoint_urls_and_tunnel_ports_require_real_addresses() {
    for yaml in [
        DESIGN.replace("https://robot.example.invalid:8443", "https://"),
        DESIGN.replace(
            "https://robot.example.invalid:8443",
            "https://robot.example.invalid:not-a-port",
        ),
        DESIGN.replace("localBind: 127.0.0.1:18781", "localBind: 127.0.0.1:999999"),
        DESIGN.replace("remoteBind: 127.0.0.1:8781", "remoteBind: 127.0.0.1:0"),
    ] {
        assert!(Deployment::parse(&yaml)
            .unwrap()
            .validate_topology()
            .is_err());
    }
}
