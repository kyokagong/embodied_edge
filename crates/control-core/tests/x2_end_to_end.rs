//! End-to-end 3-process integration tests for Lingxi X2 Phase 1:
//! `control-core` (`X2ApiState` + `RemotePolicyBackend`) -> `policy-runner` (`x2-passthrough`) -> `x2-sdk-server` (`mock_mode`).
use axum::{
    body::{to_bytes, Body},
    http::{header, Method, Request, StatusCode},
};
use control_core::{
    blinkmorph::{processes::ProcessManager, ControlService},
    console_access::ConsoleAccess,
    policy_remote::RemotePolicyBackend,
    x2::X2ApiState,
};
use edge_core::x2::STOW_ARM_POSE;
use serde_json::{json, Value};
use std::{
    fs,
    os::unix::fs::PermissionsExt,
    path::{Path, PathBuf},
    process::{Child, Command, Stdio},
    time::{Duration, Instant},
};
use tower::ServiceExt;

struct ChildGuard(Child);
impl Drop for ChildGuard {
    fn drop(&mut self) {
        let _ = self.0.kill();
        let _ = self.0.wait();
    }
}

fn target_debug_dir() -> PathBuf {
    std::env::current_exe()
        .unwrap()
        .parent()
        .unwrap()
        .parent()
        .unwrap()
        .to_path_buf()
}

fn wait_for_file(path: &Path, timeout: Duration) {
    let deadline = Instant::now() + timeout;
    while Instant::now() < deadline {
        if path.exists() {
            return;
        }
        std::thread::sleep(Duration::from_millis(25));
    }
    panic!("timed out waiting for {}", path.display());
}

fn spawn_x2_stack(
    dir: &Path,
    writable: bool,
) -> (ChildGuard, ChildGuard, axum::Router, String) {
    let run_dir = dir.join("run");
    let log_dir = dir.join("logs");
    fs::create_dir_all(&run_dir).unwrap();
    fs::set_permissions(&run_dir, fs::Permissions::from_mode(0o700)).unwrap();
    fs::create_dir_all(&log_dir).unwrap();

    let rt_sock = run_dir.join("x2-runtime.sock");
    let pol_sock = run_dir.join("x2-policy.sock");
    let rt_cfg = dir.join("x2-runtime.json");
    let pol_cfg = dir.join("x2-policy.json");

    fs::write(
        &rt_cfg,
        serde_json::to_vec_pretty(&json!({
            "schema": "embodied.x2.runtime/v1",
            "writable": writable,
            "robot_sn": "X220026C3Z0041",
            "log_dir": log_dir,
            "mock_mode": true
        }))
        .unwrap(),
    )
    .unwrap();
    fs::set_permissions(&rt_cfg, fs::Permissions::from_mode(0o600)).unwrap();

    fs::write(
        &pol_cfg,
        serde_json::to_vec_pretty(&json!({
            "schema": "embodied.x2.passthrough_policy/v1",
            "model_contract": "x2-passthrough-v1",
            "policy_mode": "x2-passthrough",
            "runtime_socket": rt_sock,
            "log_dir": log_dir
        }))
        .unwrap(),
    )
    .unwrap();
    fs::set_permissions(&pol_cfg, fs::Permissions::from_mode(0o600)).unwrap();

    let bin_dir = target_debug_dir();
    let rt_bin = bin_dir.join("x2-sdk-server");
    let pol_bin = bin_dir.join("policy-runner");
    assert!(rt_bin.exists(), "build x2-sdk-server first");
    assert!(pol_bin.exists(), "build policy-runner first");

    let rt_child = ChildGuard(
        Command::new(&rt_bin)
            .args([
                "--config",
                rt_cfg.to_str().unwrap(),
                "--socket",
                rt_sock.to_str().unwrap(),
            ])
            .stdin(Stdio::null())
            .stdout(Stdio::null())
            .stderr(Stdio::inherit())
            .spawn()
            .expect("spawn x2-sdk-server"),
    );
    wait_for_file(&rt_sock, Duration::from_secs(5));

    let pol_child = ChildGuard(
        Command::new(&pol_bin)
            .args([
                "--adapter",
                "x2-passthrough",
                "--config",
                pol_cfg.to_str().unwrap(),
                "--socket",
                pol_sock.to_str().unwrap(),
            ])
            .stdin(Stdio::null())
            .stdout(Stdio::null())
            .stderr(Stdio::inherit())
            .spawn()
            .expect("spawn policy-runner"),
    );
    wait_for_file(&pol_sock, Duration::from_secs(5));

    let authority = "127.0.0.1:8772".to_string();
    let backend = RemotePolicyBackend::connect(pol_sock).unwrap();
    let x2_client = backend.x2_client();
    let service = ControlService::new(
        authority.clone(),
        Box::new(backend),
        ProcessManager::new(vec![]).unwrap(),
    )
    .unwrap()
    .with_robot("x2");
    let access = ConsoleAccess::new(authority.clone(), false).unwrap();
    let app = access.protect(
        service.router().merge(
            X2ApiState::new(service, x2_client, "http://127.0.0.1:19741".into(), Some(log_dir))
                .router(),
        ),
    );
    (rt_child, pol_child, app, authority)
}

async fn get_json(app: &axum::Router, authority: &str, uri: &str) -> (StatusCode, Value) {
    let resp = app
        .clone()
        .oneshot(
            Request::builder()
                .uri(uri)
                .header(header::HOST, authority)
                .body(Body::empty())
                .unwrap(),
        )
        .await
        .unwrap();
    let status = resp.status();
    let bytes = to_bytes(resp.into_body(), 512 * 1024).await.unwrap();
    (status, serde_json::from_slice(&bytes).unwrap())
}

async fn post_json(
    app: &axum::Router,
    authority: &str,
    uri: &str,
    body: Value,
) -> (StatusCode, Value) {
    let resp = app
        .clone()
        .oneshot(
            Request::builder()
                .method(Method::POST)
                .uri(uri)
                .header(header::HOST, authority)
                .header(header::CONTENT_TYPE, "application/json")
                .body(Body::from(body.to_string()))
                .unwrap(),
        )
        .await
        .unwrap();
    let status = resp.status();
    let bytes = to_bytes(resp.into_body(), 512 * 1024).await.unwrap();
    (status, serde_json::from_slice(&bytes).unwrap())
}

async fn wait_connected(app: &axum::Router, authority: &str) {
    let deadline = Instant::now() + Duration::from_secs(5);
    while Instant::now() < deadline {
        let (_, caps) = get_json(app, authority, "/v1/capabilities").await;
        if caps["policy_service"]["connected"] == true && caps["runtime_connected"] == true {
            return;
        }
        tokio::time::sleep(Duration::from_millis(50)).await;
    }
    panic!("stack did not reach connected state");
}

#[tokio::test]
async fn x2_m1_readonly_stack_rejects_all_writes_with_403() {
    let dir = std::env::temp_dir().join(format!("x2-e2e-ro-{}", rand::random::<u64>()));
    fs::create_dir_all(&dir).unwrap();
    fs::set_permissions(&dir, fs::Permissions::from_mode(0o700)).unwrap();

    let (_rt, _pol, app, auth) = spawn_x2_stack(&dir, false);
    wait_connected(&app, &auth).await;

    let (st, caps) = get_json(&app, &auth, "/v1/capabilities").await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(caps["robot_family"], "x2");
    assert_eq!(caps["policy_service"]["mode"], "passthrough");
    assert_eq!(caps["policy_service"]["model_loaded"], false);
    assert!(caps["policy_service"]["loaded_policy"].is_null());
    assert_eq!(caps["runtime_read_only"], true);
    assert_eq!(caps["execution_available"], false);

    let (st, tel) = get_json(&app, &auth, "/v1/x2/telemetry").await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(tel["joints"].as_array().unwrap().len(), 33);
    assert_eq!(tel["imu"].as_array().unwrap().len(), 2);
    assert_eq!(tel["policy_service"]["model_loaded"], false);

    // Every write endpoint MUST return 403 in read-only mode
    let (st, _) = post_json(
        &app,
        &auth,
        "/v1/skills/locomotion",
        json!({"request_id":"ro-1","vx_m_s":0.2,"vy_m_s":0.0,"wz_rad_s":0.0,"ttl_ms":300}),
    )
    .await;
    assert_eq!(st, StatusCode::FORBIDDEN);

    let (st, _) = post_json(
        &app,
        &auth,
        "/v1/x2/mode",
        json!({"request_id":"ro-2","mode":"upper_body"}),
    )
    .await;
    assert_eq!(st, StatusCode::FORBIDDEN);

    let (st, _) = post_json(&app, &auth, "/v1/stop", json!({"request_id":"ro-3"})).await;
    assert_eq!(st, StatusCode::FORBIDDEN);

    assert_eq!(caps["vision_streams"].as_array().unwrap().len(), 8);

    // Unified console HTML page (/console) renders cleanly with strict CSP + data: img-src, and /x2 redirects to /console
    let page = app
        .clone()
        .oneshot(
            Request::builder()
                .uri("/console")
                .header(header::HOST, &auth)
                .body(Body::empty())
                .unwrap(),
        )
        .await
        .unwrap();
    assert_eq!(page.status(), StatusCode::OK);
    let csp = page.headers().get("content-security-policy").unwrap().to_str().unwrap();
    assert!(csp.contains("img-src 'self' data: blob:"));
    let redir = app
        .clone()
        .oneshot(
            Request::builder()
                .uri("/x2")
                .header(header::HOST, &auth)
                .body(Body::empty())
                .unwrap(),
        )
        .await
        .unwrap();
    assert_eq!(redir.status(), StatusCode::TEMPORARY_REDIRECT);
    assert_eq!(redir.headers().get(header::LOCATION).unwrap(), "/console");

    let _ = fs::remove_dir_all(&dir);
}

#[tokio::test]
async fn x2_m2_m3_writable_stack_locomotion_upper_sequence_and_stop() {
    let dir = std::env::temp_dir().join(format!("x2-e2e-rw-{}", rand::random::<u64>()));
    fs::create_dir_all(&dir).unwrap();
    fs::set_permissions(&dir, fs::Permissions::from_mode(0o700)).unwrap();

    let (_rt, _pol, app, auth) = spawn_x2_stack(&dir, true);
    wait_connected(&app, &auth).await;

    let (_, caps) = get_json(&app, &auth, "/v1/capabilities").await;
    assert_eq!(caps["runtime_read_only"], false);
    assert_eq!(caps["execution_available"], true);
    assert_eq!(caps["policy_service"]["model_loaded"], false);

    // 1. Locomotion accepted (202) and clamped
    let (st, _) = post_json(
        &app,
        &auth,
        "/v1/skills/locomotion",
        json!({"request_id":"rw-loc-1","vx_m_s":0.3,"vy_m_s":0.0,"wz_rad_s":0.2,"ttl_ms":300}),
    )
    .await;
    assert_eq!(st, StatusCode::ACCEPTED);

    // 2. StopAndStand returns 202 and converges to stood_stable
    let (st, _) = post_json(
        &app,
        &auth,
        "/v1/stop",
        json!({"request_id":"rw-stop-1","reason":"test"}),
    )
    .await;
    assert_eq!(st, StatusCode::ACCEPTED);
    let mut converged = false;
    for _ in 0..30 {
        tokio::time::sleep(Duration::from_millis(50)).await;
        let (_, tel) = get_json(&app, &auth, "/v1/x2/telemetry").await;
        if tel["runtime"]["stop_state"] == "stood_stable" {
            converged = true;
            break;
        }
    }
    assert!(converged, "StopAndStand did not converge to stood_stable");

    // 3. Enter UPPERBODY_REMOTE_SPLIT mode
    let (st, _) = post_json(
        &app,
        &auth,
        "/v1/x2/mode",
        json!({"request_id":"rw-mode-1","mode":"upper_body"}),
    )
    .await;
    assert_eq!(st, StatusCode::ACCEPTED);
    tokio::time::sleep(Duration::from_millis(120)).await;

    // 4. Decoupled claw target + out-of-bounds sequence rejected with 422
    let (st, _) = post_json(
        &app,
        &auth,
        "/v1/x2/upper_body/target",
        json!({"request_id":"rw-ub-1","left_claw":0.5}),
    )
    .await;
    assert_eq!(st, StatusCode::ACCEPTED);

    let mut bad_arm = STOW_ARM_POSE;
    bad_arm[3] = 1.0; // out of elbow URDF limit [-2.3556, 0.0]
    let (st, _) = post_json(
        &app,
        &auth,
        "/v1/skills/manipulation/sequence",
        json!({
            "request_id":"rw-seq-bad",
            "task_id":"seq-bad",
            "fps":10.0,
            "frames":[{"t_s":0.0,"arm_pos":bad_arm}]
        }),
    )
    .await;
    assert_eq!(st, StatusCode::UNPROCESSABLE_ENTITY);

    // Valid 2-frame manipulation sequence accepted (202)
    let (st, _) = post_json(
        &app,
        &auth,
        "/v1/skills/manipulation/sequence",
        json!({
            "request_id":"rw-seq-ok",
            "task_id":"seq-ok",
            "fps":20.0,
            "frames":[
                {"t_s":0.0,"left_claw":0.4},
                {"t_s":0.05,"left_claw":0.6,"arm_pos":STOW_ARM_POSE}
            ]
        }),
    )
    .await;
    assert_eq!(st, StatusCode::ACCEPTED);

    // Verify separated audit logs exist and passthrough log marks inference=false
    let pt_log = fs::read_to_string(dir.join("logs/passthrough-task.jsonl")).unwrap();
    assert!(pt_log.contains("\"inference\":false"));
    assert!(dir.join("logs/sdk-command.jsonl").exists());
    assert!(dir.join("logs/control-ops.jsonl").exists());

    let _ = fs::remove_dir_all(&dir);
}
