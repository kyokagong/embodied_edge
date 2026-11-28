//! Native model task controller. All ROS/HAL ownership belongs to q1-rt.
use crate::session::OperatorLease;
use axum::{
    extract::{Query, State},
    http::{HeaderMap, StatusCode},
    response::{Html, IntoResponse},
    routing::{get, post},
    Json, Router,
};
use clap::Parser;
use edge_core::compat::q1::{
    flight::Recorder,
    hardware::{Hardware, NAMES},
    policy::PROTOCOL,
    types::{clock, BridgeStatus, Request},
};
use policy_runner::adapters::blinkmimic::{
    model::Model,
    package::Package,
    reference::{self, Clip},
    task::{TaskState, SUPPORTED_STAND_ENTRY_JOINT_ERROR_RAD},
};
use policy_runner::scheduler::Core;
use serde_json::{json, Value};
use std::{
    collections::{BTreeMap, VecDeque},
    path::PathBuf,
    sync::{
        atomic::{AtomicBool, Ordering},
        Arc, Mutex,
    },
    time::Duration,
};
#[derive(Parser)]
#[command(about = "Q1 native policy controller; ROS/HAL writes belong to q1-rt")]
struct Options {
    #[arg(long)]
    model_dir: PathBuf,
    #[arg(long)]
    hardware_profile: PathBuf,
    #[arg(long)]
    socket: Option<PathBuf>,
    /// Validate package, references, hardware compatibility and real ONNX golden vectors; no IPC/ROS.
    #[arg(long)]
    check_only: bool,
    #[arg(long, default_value_t = 1)]
    ort_threads: usize,
    #[arg(long, default_value = "0.0.0.0")]
    host: String,
    #[arg(long, default_value_t = 8768)]
    port: u16,
    /// The only robot instance exposed by this service's versioned API.
    #[arg(long, default_value = "q1")]
    robot_id: String,
    #[arg(long)]
    private_trace_file: Option<PathBuf>,
}
struct App {
    robot_id: String,
    core: Arc<Mutex<Core>>,
    lease: Mutex<OperatorLease>,
    request_ids: Mutex<VecDeque<(String, String, PolicyCommand)>>,
    hardware: Hardware,
    package: Arc<Package>,
    clips: Arc<BTreeMap<String, Clip>>,
    profile_sha256: String,
    profile_path: PathBuf,
    requests: Arc<Mutex<VecDeque<Request>>>,
    flight: Recorder<Value>,
}
#[derive(Clone, PartialEq)]
struct PolicyCommand {
    action: String,
    clip_id: Option<String>,
}
fn snapshot(app: &App) -> Value {
    let c = app.core.lock().unwrap();
    let now = clock();
    json!({"controller":"q1_policy","inference_location":"Q1","architecture":std::env::consts::ARCH,
        "policy_protocol":c.bridge.policy_protocol,"phase":c.phase,"enabled":c.enabled,"fault":c.fault,"guard_fault":c.bridge.fault,"bridge":c.bridge,"task":c.task,
        "input_count":c.input_count,"policy_steps":c.input_count,"model_count":c.model_count,"inference_ms":c.inference_ms,
        "input_shapes":{"obs_history":[1,10,78],"goal":[1,594]},"output_shape":[1,22],"policy_hz":50,
        "model_sha256":app.package.model_sha256,"profile_sha256":app.profile_sha256,
        "model":{"iteration":app.package.iteration,"sha256":app.package.model_sha256,"contract_sha256":app.package.contract_sha256,"path":app.package.root},
        "config":{"path":app.profile_path,"sha256":app.profile_sha256},"qualification":app.package.contract["qualification"],
        "standing_entry_limits":{"max_joint_error_rad":SUPPORTED_STAND_ENTRY_JOINT_ERROR_RAD,"max_gravity_error_rad":app.hardware.max_tilt_rad},
        "motions":app.clips.iter().filter(|(id,_)|id.as_str()!="command_000").map(|(id,c)|json!({"id":id,"frames_50hz":c.len(),"metadata":c.metadata})).collect::<Vec<_>>(),
        "joint_names":NAMES,"home":app.package.home,"target":c.target,"raw_action":c.raw,"events":c.events,"parity":c.parity,
        "sensor_age_ms":(now-c.bridge.sensors.joints_at.min(c.bridge.sensors.imu_at))*1000.,
        "feedback_age_ms":(now-c.bridge.sensors.joints_at.min(c.bridge.sensors.imu_at))*1000.,
        "effort_limits_nm":app.hardware.stand_trial.as_ref().map(|t|t.effort_limit),
        "policy_velocity_limits_rad_s":app.hardware.stand_trial.as_ref().map(|t|t.policy_velocity_limit),
        "blockers":c.bridge.blockers,"flight_log":{"directory":app.flight.directory,"dropped":app.flight.stats.dropped.load(Ordering::Relaxed)}})
}
fn platform_snapshot(app: &App, client: Option<&str>) -> Value {
    let c = app.core.lock().unwrap();
    let now = clock();
    let catalog = policy_capabilities(app,&c,client,now).into_iter().map(|capability| json!({"effective":capability.effective(), "reasons":capability.reasons(), "capability":capability})).collect::<Vec<_>>();
    json!({"schema":"embodied.capabilities/v1", "robot_family":"q1", "controller":"q1-policy",
        "hardware_mode":c.bridge.mode, "platform_motion_authorized":c.enabled,
        "model_sha256":app.package.model_sha256, "capabilities":catalog,
        "scope":"read-only compatibility catalog; legacy actions retain their existing admission checks"})
}
fn policy_capabilities(
    app: &App,
    c: &Core,
    client: Option<&str>,
    now: f64,
) -> Vec<edge_core::capability::Capability> {
    use policy_runner::adapters::blinkmimic::platform::{capabilities, PolicyStatus};
    capabilities(&PolicyStatus {
        feedback_valid: c
            .bridge
            .sensors
            .validate(
                now,
                app.hardware.state_timeout_s,
                app.hardware.sensor_skew_s,
            )
            .is_ok(),
        protocol_matches: c.bridge.policy_protocol == PROTOCOL,
        faulted: c.fault.is_some() || c.bridge.fault.is_some() || !c.bridge.blockers.is_empty(),
        operator_authorized: client.is_some_and(|id| app.lease.lock().unwrap().owns(id, now)),
        hardware_qualified: app.package.contract["qualification"]["hardware_qualified"] == true
            && app.package.contract["qualification"]["full_task_qualified"] == true,
    })
}
fn reject(code: StatusCode, error: impl Into<String>) -> axum::response::Response {
    (code, Json(json!({"ok":false,"error":error.into()}))).into_response()
}
fn check_origin(headers: &HeaderMap) -> bool {
    let Some(host) = headers.get("host").and_then(|x| x.to_str().ok()) else {
        return false;
    };
    let valid = host
        .parse::<axum::http::uri::Authority>()
        .ok()
        .is_some_and(|a| matches!(a.host(), "192.168.54.41" | "localhost" | "127.0.0.1"));
    valid
        && !headers.get("origin").is_some_and(|x| {
            x.to_str().ok() != Some(&format!("http://{host}"))
                && x.to_str().ok() != Some(&format!("https://{host}"))
        })
}
async fn action(
    State(app): State<Arc<App>>,
    headers: HeaderMap,
    Json(v): Json<Value>,
) -> axum::response::Response {
    if !check_origin(&headers) {
        return reject(StatusCode::FORBIDDEN, "Host/Origin不允许");
    }
    let Some(client) = v["client_id"]
        .as_str()
        .filter(|v| !v.is_empty() && v.len() < 100)
    else {
        return reject(StatusCode::BAD_REQUEST, "client_id缺失");
    };
    let name = v["action"].as_str().unwrap_or("");
    let now = clock();
    let mut c = app.core.lock().unwrap();
    if name == "pair" || name == "heartbeat" {
        let Some(seq) = v["sequence"].as_u64() else {
            return reject(StatusCode::BAD_REQUEST, "缺少心跳序号");
        };
        if let Err(error) = app.lease.lock().unwrap().renew(client, seq, now) {
            let status = if error == "另一操作者正在控制" {
                StatusCode::CONFLICT
            } else {
                StatusCode::BAD_REQUEST
            };
            return reject(status, error);
        }
        c.operator_at = app.lease.lock().unwrap().last_input_at();
        return Json(json!({"ok":true})).into_response();
    }
    let Some(id) = v["request_id"]
        .as_str()
        .filter(|v| !v.is_empty() && v.len() < 100)
    else {
        return reject(StatusCode::BAD_REQUEST, "request_id缺失");
    };
    let fingerprint = PolicyCommand {
        action: name.into(),
        clip_id: if name == "play_motion" {
            v["clip"]
                .as_str()
                .or(v["clip_id"].as_str())
                .map(String::from)
        } else {
            None
        },
    };
    if let Some((_, _, old)) = app
        .request_ids
        .lock()
        .unwrap()
        .iter()
        .find(|(owner, old, _)| owner == client && old == id)
    {
        return if old == &fingerprint {
            Json(json!({"ok":true,"duplicate":true})).into_response()
        } else {
            reject(
                StatusCode::CONFLICT,
                "request_id already identifies a different command",
            )
        };
    }
    // A cached receipt is read-only; a retry must neither execute nor renew a lease.
    // Only requests not already accepted proceed to current authorization checks.
    if !matches!(name, "hold" | "release") && !app.lease.lock().unwrap().owns(client, now) {
        return reject(StatusCode::CONFLICT, "请先连接控制器");
    }
    let result: Result<(), String> = (|| {
        match name {
            "hold" | "release" | "reset" => {
                let request = match name {
                    "hold" => c.bridge.session.map(|session| Request::Disarm { session }),
                    "release" => Some(Request::Release {
                        session: c.bridge.session,
                    }),
                    _ => Some(Request::Reset {
                        session: c.bridge.session.unwrap_or(0),
                    }),
                };
                if let Some(request) = request {
                    let mut q = app.requests.lock().unwrap();
                    if q.len() >= 16 {
                        return Err("RT请求队列已满".into());
                    }
                    q.push_back(request);
                }
                c.enabled = false;
                c.initializing = false;
                c.generation += 1;
                c.fault = None;
                c.phase = match name {
                    "release" => "RELEASING",
                    "reset" => "RESETTING",
                    _ => "HOLDING",
                }
                .into();
            }
            "start_policy" | "stand" | "play_motion" | "sit" | "lie" | "getup"
            | "cancel_motion" => {
                if c.bridge.policy_protocol != PROTOCOL {
                    return Err("需要匹配的q1-rt --policy-v2".into());
                }
                c.bridge.sensors.validate(
                    now,
                    app.hardware.state_timeout_s,
                    app.hardware.sensor_skew_s,
                )?;
                if let Some(e) = c.bridge.fault.as_ref().or(c.fault.as_ref()) {
                    return Err(format!("请先处理故障并复位：{e}"));
                }
                if !c.bridge.blockers.is_empty() {
                    return Err(c.bridge.blockers.join(";"));
                }
                if c.bridge
                    .sensors
                    .temperature
                    .iter()
                    .any(|t| *t > app.hardware.max_temperature)
                {
                    return Err("温度超限".into());
                }
                if name == "cancel_motion" && !c.enabled {
                    return Ok(());
                }
                let mut next = c.task.clone();
                next.request_for_control(
                    c.enabled,
                    name,
                    v["clip"].as_str().or(v["clip_id"].as_str()),
                    &app.clips,
                    &c.bridge.sensors,
                    &app.hardware,
                )?;
                if !c.enabled {
                    if c.bridge.sensors.qd.iter().any(|v| v.abs() > 0.3) {
                        return Err("接管前关节须静止".into());
                    }
                    if (0..22).any(|i| {
                        c.bridge.sensors.q[i] < app.hardware.lower[i] - 0.01
                            || c.bridge.sensors.q[i] > app.hardware.upper[i] + 0.01
                    }) {
                        return Err("实测位置超出接管范围".into());
                    }
                    c.generation += 1;
                    c.enabled = true;
                    c.initializing = true;
                    c.takeover_began = now;
                    c.initial_sequence = None;
                    c.phase = "ARMING".into();
                }
                c.task = next;
            }
            _ => return Err("未知操作".into()),
        }
        Ok(())
    })();
    let error = result.as_ref().err().cloned();
    app.flight.record(
        json!({"kind":"event","at":now,"action":name,"request_id":id,"task":c.task,"error":error}),
    );
    if let Err(error) = result {
        return reject(StatusCode::BAD_REQUEST, error);
    }
    if app.request_ids.lock().unwrap().len() >= 128 {
        app.request_ids.lock().unwrap().pop_front();
    }
    app.request_ids
        .lock()
        .unwrap()
        .push_back((client.into(), id.into(), fingerprint));
    c.event(format!("操作 {name}"));
    Json(json!({"ok":true})).into_response()
}
pub async fn run() -> Result<(), Box<dyn std::error::Error>> {
    let o = Options::parse();
    if !edge_core::control::valid_robot_id(&o.robot_id) {
        return Err("Invalid robot instance id".into());
    }
    let package = Arc::new(Package::load(&o.model_dir)?);
    let hardware = Hardware::load(&o.hardware_profile)?;
    package.validate_hardware(&hardware)?;
    let clips = Arc::new(reference::load(&package)?);
    let mut model = Model::load(&package, o.ort_threads)?;
    let parity = model.golden(&package)?;
    let profile_sha256 = policy_runner::integrity::hash(&o.hardware_profile)?;
    if o.check_only {
        println!(
            "{}",
            json!({"ok":true,"controller":"q1_policy","model_sha256":package.model_sha256,"profile_sha256":profile_sha256,"iteration":package.iteration,"references":clips.len(),"parity":parity,"ros_initialized":false,"hardware_writes":false,"policy_protocol":PROTOCOL,"standing_entry_limits":{"max_joint_error_rad":SUPPORTED_STAND_ENTRY_JOINT_ERROR_RAD,"max_gravity_error_rad":hardware.max_tilt_rad}})
        );
        return Ok(());
    }
    let socket = o.socket.ok_or("--socket required unless --check-only")?;
    let flight_path = o
        .private_trace_file
        .as_ref()
        .and_then(|p| p.parent())
        .unwrap_or_else(|| socket.parent().unwrap())
        .join("flight");
    let flight = Recorder::<Value>::open(&flight_path, "policy", 64 * 1024 * 1024)?;
    flight.manifest(&json!({"schema":2,"model_sha256":package.model_sha256,"model_contract":package.contract,"profile_sha256":profile_sha256,"hardware":hardware,"parity":parity,"previous_action_semantics":"last successfully HAL-published clipped raw before actuator constraints"}))?;
    let core = Arc::new(Mutex::new(Core {
        bridge: BridgeStatus::default(),
        task: TaskState::new(),
        enabled: false,
        initializing: false,
        takeover_began: 0.,
        initial_sequence: None,
        generation: 0,
        phase: "CONNECTING".into(),
        fault: None,
        target: [0.; 22],
        raw: [0.; 22],
        input_count: 0,
        model_count: 0,
        inference_ms: 0.,
        operator_at: 0.,

        events: VecDeque::new(),
        parity,
    }));
    let requests = Arc::new(Mutex::new(VecDeque::<Request>::new()));
    let quit = Arc::new(AtomicBool::new(false));
    policy_runner::scheduler::start(
        core.clone(),
        hardware.clone(),
        package.clone(),
        clips.clone(),
        model,
        socket,
        flight.clone(),
        requests.clone(),
        quit.clone(),
    )?;
    let app = Arc::new(App {
        robot_id: o.robot_id,
        lease: Mutex::new(OperatorLease::new(0.6)?),
        request_ids: Mutex::new(VecDeque::new()),
        core,
        hardware,
        package,
        clips,
        profile_sha256,
        profile_path: o.hardware_profile,
        requests,
        flight,
    });
    let routes = router(app.clone());
    let listener = tokio::net::TcpListener::bind((o.host.as_str(), o.port)).await?;
    println!(
        "Q1 native policy console listening on {}:{}",
        o.host, o.port
    );
    axum::serve(listener, routes)
        .with_graceful_shutdown(async move {
            let mut term =
                tokio::signal::unix::signal(tokio::signal::unix::SignalKind::terminate()).unwrap();
            tokio::select! {_=tokio::signal::ctrl_c()=>{},_=term.recv()=>{}}
            if let Some(session) = app.core.lock().unwrap().bridge.session {
                app.requests
                    .lock()
                    .unwrap()
                    .push_back(Request::Disarm { session });
            }
            tokio::time::sleep(Duration::from_millis(100)).await;
            quit.store(true, Ordering::Release);
        })
        .await?;
    Ok(())
}

fn policy_control_session(
    app: &App,
    client: Option<&str>,
    now: f64,
) -> edge_core::control::SessionStatus {
    let lease = app.lease.lock().unwrap();
    let active = lease.active(now);
    edge_core::control::SessionStatus {
        schema: "embodied.control_session/v1",
        robot_id: app.robot_id.clone(),
        active,
        authorized: client.is_some_and(|client| lease.owns(client, now)),
        timeout_ms: 600,
        input_sequence: None,
        input_age_ms: if active {
            Some((now - lease.last_input_at()).max(0.) * 1000.)
        } else {
            None
        },
    }
}

async fn unified_policy(
    State(app): State<Arc<App>>,
    request: axum::extract::Request,
) -> axum::response::Response {
    use crate::unified as api;
    use axum::http::Method;
    use edge_core::control::*;
    if !check_origin(request.headers()) {
        return api::reject(
            StatusCode::FORBIDDEN,
            ErrorCode::Forbidden,
            "Host/Origin not allowed",
        );
    }
    let path = request.uri().path().to_owned();
    let resource = match api::resource(&path, &app.robot_id) {
        Ok(r) => r,
        Err(e) => return e,
    };
    if request.method() == Method::GET {
        let client = api::client_query(&request);
        return match resource {
            "" => api::identity(&app.robot_id, "q1.policy"),
            "state" => {
                let c = app.core.lock().unwrap();
                let now = clock();
                api::reply(
                    StatusCode::OK,
                    RobotStatus {
                        schema: "embodied.robot_state/v1",
                        robot_id: app.robot_id.clone(),
                        controller: "q1.policy",
                        phase: c.phase.clone(),
                        platform_motion_authorized: c.enabled,
                        hardware_mode: if c.bridge.mode.is_empty() {
                            None
                        } else {
                            Some(c.bridge.mode.clone())
                        },
                        hardware_connected: c
                            .bridge
                            .sensors
                            .validate(
                                now,
                                app.hardware.state_timeout_s,
                                app.hardware.sensor_skew_s,
                            )
                            .is_ok(),
                        feedback_age_ms: if c.bridge.sensors.complete && c.bridge.sensors.imu_valid
                        {
                            Some(
                                (now - c.bridge.sensors.joints_at.min(c.bridge.sensors.imu_at))
                                    .max(0.)
                                    * 1000.,
                            )
                        } else {
                            None
                        },
                        fault: c.fault.clone().or_else(|| c.bridge.fault.clone()),
                        control: policy_control_session(&app, client.as_deref(), now),
                    },
                )
            }
            "control/session" => api::reply(
                StatusCode::OK,
                policy_control_session(&app, client.as_deref(), clock()),
            ),
            "capabilities" => {
                let c = app.core.lock().unwrap();
                let catalog = policy_capabilities(&app, &c, client.as_deref(), clock());
                api::reply(
                    StatusCode::OK,
                    CapabilityCatalog {
                        schema: "embodied.capabilities/v1",
                        robot_id: app.robot_id.clone(),
                        capabilities: catalog,
                    },
                )
            }
            "actions" => api::actions(
                &app.robot_id,
                "q1.policy",
                &[
                    "start_policy",
                    "stand",
                    "play_motion",
                    "sit",
                    "lie",
                    "getup",
                    "reset",
                ],
            ),
            _ => api::reject(
                StatusCode::NOT_FOUND,
                ErrorCode::NotFound,
                "Unknown API route",
            ),
        };
    }
    if request.method() != Method::POST {
        return api::reject(
            StatusCode::METHOD_NOT_ALLOWED,
            ErrorCode::MethodNotAllowed,
            "POST required",
        );
    }
    if let Err(error) = api::check_write(request.headers(), None) {
        return error;
    }
    let headers = request.headers().clone();
    let (payload, request_id, sequence) = match resource {
        "control/sessions" => {
            let value: SessionRequest = match api::body(request).await {
                Ok(v) => v,
                Err(e) => return e,
            };
            if !valid_client_id(&value.client_id) {
                return api::reject(
                    StatusCode::BAD_REQUEST,
                    ErrorCode::InvalidRequest,
                    "Invalid client_id",
                );
            }
            if value.input.is_some() {
                return api::reject(StatusCode::UNPROCESSABLE_ENTITY,ErrorCode::UnsupportedCapability,"Policy sessions accept human heartbeat only; normalized drive input is not implemented");
            }
            (
                json!({"client_id":value.client_id,"sequence":value.sequence.0,"action":"heartbeat"}),
                None,
                Some(value.sequence),
            )
        }
        "control/inputs" => {
            let _: InputRequest = match api::body(request).await {
                Ok(v) => v,
                Err(e) => return e,
            };
            return api::reject(
                StatusCode::UNPROCESSABLE_ENTITY,
                ErrorCode::UnsupportedCapability,
                "Normalized drive input is not implemented by this policy controller",
            );
        }
        "commands" => {
            let value: CommandRequest = match api::body(request).await {
                Ok(v) => v,
                Err(e) => return e,
            };
            if !valid_client_id(&value.client_id) || !valid_client_id(&value.request_id) {
                return api::reject(
                    StatusCode::BAD_REQUEST,
                    ErrorCode::InvalidRequest,
                    "Invalid client_id or request_id",
                );
            }
            let (name, clip) = match &value.command {
                Command::ProtectiveStop => ("hold", None),
                Command::Release => ("release", None),
                Command::CancelTask => ("cancel_motion", None),
                Command::NamedAction { action_id, clip_id } => {
                    let Some(name) = action_id.strip_prefix("q1.policy.").filter(|name| {
                        [
                            "start_policy",
                            "stand",
                            "play_motion",
                            "sit",
                            "lie",
                            "getup",
                            "reset",
                        ]
                        .contains(name)
                    }) else {
                        return api::reject(
                            StatusCode::UNPROCESSABLE_ENTITY,
                            ErrorCode::UnsupportedCapability,
                            "Unknown or unsupported action",
                        );
                    };
                    if (name == "play_motion"
                        && !clip_id.as_ref().is_some_and(|id| valid_client_id(id)))
                        || (name != "play_motion" && clip_id.is_some())
                    {
                        return api::reject(
                            StatusCode::BAD_REQUEST,
                            ErrorCode::InvalidRequest,
                            "play_motion requires clip_id; other actions do not accept it",
                        );
                    }
                    (name, clip_id.clone())
                }
                _ => {
                    return api::reject(
                        StatusCode::UNPROCESSABLE_ENTITY,
                        ErrorCode::UnsupportedCapability,
                        "This controller has no hardware emergency stop implementation",
                    )
                }
            };
            (
                json!({"client_id":value.client_id,"request_id":value.request_id,"action":name,"clip_id":clip}),
                Some(value.request_id),
                None,
            )
        }
        _ => {
            return api::reject(
                StatusCode::NOT_FOUND,
                ErrorCode::NotFound,
                "Unknown API route",
            )
        }
    };
    // The legacy action handler remains the sole policy command/lease admission path.
    let response = action(State(app.clone()), headers, Json(payload)).await;
    let status = response.status();
    let bytes = match axum::body::to_bytes(response.into_body(), 32768).await {
        Ok(v) => v,
        Err(_) => {
            return api::reject(
                StatusCode::INTERNAL_SERVER_ERROR,
                ErrorCode::Unavailable,
                "Controller response unavailable",
            )
        }
    };
    let value: Value = serde_json::from_slice(&bytes).unwrap_or(Value::Null);
    if !status.is_success() {
        let message = value["error"]
            .as_str()
            .unwrap_or("Controller rejected request")
            .to_owned();
        return if status == StatusCode::FORBIDDEN {
            api::reject(status, ErrorCode::Forbidden, message)
        } else if message.contains("队列已满") {
            api::reject(
                StatusCode::SERVICE_UNAVAILABLE,
                ErrorCode::Unavailable,
                message,
            )
        } else {
            api::admission_error(message)
        };
    }
    api::reply(
        if request_id.is_some() {
            StatusCode::ACCEPTED
        } else {
            StatusCode::OK
        },
        api::receipt(
            &app.robot_id,
            request_id,
            sequence,
            value["duplicate"] == true,
        ),
    )
}

fn router(app: Arc<App>) -> Router {
    Router::new()
        .route(
            "/",
            get(|| async { Html(include_str!(concat!(env!("CARGO_MANIFEST_DIR"), "/../../console-web/src/app/policy.html"))) }),
        )
        .route(
            "/policy.js",
            get(|| async {
                (
                    [(
                        axum::http::header::CONTENT_TYPE,
                        "text/javascript; charset=utf-8",
                    )],
                    include_str!(concat!(env!("CARGO_MANIFEST_DIR"), "/../../console-web/src/app/policy.js")),
                )
            }),
        )
        .route(
            "/supermimic.css",
            get(|| async {
                (
                    [(axum::http::header::CONTENT_TYPE, "text/css; charset=utf-8")],
                    include_str!(concat!(env!("CARGO_MANIFEST_DIR"), "/../../console-web/src/app/supermimic.css")),
                )
            }),
        )
        .route(
            "/api/state",
            get(|State(app): State<Arc<App>>| async move { Json(snapshot(&app)) }),
        )
        .route("/capabilities.js", get(|| async {
            ([(axum::http::header::CONTENT_TYPE, "text/javascript; charset=utf-8")],
             include_str!(concat!(env!("CARGO_MANIFEST_DIR"), "/../../console-web/src/components/capabilities.js")))
        }))
        .route("/api/platform", get(|State(app): State<Arc<App>>, Query(query): Query<BTreeMap<String, String>>| async move {
            Json(platform_snapshot(&app, query.get("client_id").map(String::as_str)))
        }))
        .route("/api/action", post(action))
        .fallback(unified_policy)
        .with_state(app)
        .merge(crate::mocap::router(vec!["localhost".into(),"127.0.0.1".into(),"192.168.54.41".into()]))
}

#[cfg(test)]
mod tests {
    use super::*;
    use axum::{
        body::{to_bytes, Body},
        http::Request as HttpRequest,
    };
    use tower::ServiceExt;
    fn offline_app() -> Arc<App> {
        let packages = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../resources/policies/q1/blinkmimic");
        let mut paths = std::fs::read_dir(packages)
            .unwrap()
            .map(|p| p.unwrap().path())
            .filter(|p| p.join("model_package.json").is_file())
            .collect::<Vec<_>>();
        paths.sort();
        let package =
            Arc::new(Package::load(&paths.pop().expect("delivered policy package")).unwrap());
        let profile_path = package
            .root
            .join("provenance/hardware/deployed_hardware.json");
        let hardware = Hardware::load(&profile_path).unwrap();
        let clips = Arc::new(reference::load(&package).unwrap());
        let core = Core {
            bridge: BridgeStatus::default(),
            task: TaskState::new(),
            enabled: false,
            initializing: false,
            takeover_began: 0.,
            initial_sequence: None,
            generation: 0,
            phase: "CONNECTING".into(),
            fault: None,
            target: [0.; 22],
            raw: [0.; 22],
            input_count: 0,
            model_count: 0,
            inference_ms: 0.,
            operator_at: 0.,
            events: VecDeque::new(),
            parity: json!({}),
        };
        Arc::new(App {
            robot_id: "q1".into(),
            core: Arc::new(Mutex::new(core)),
            lease: Mutex::new(OperatorLease::new(0.6).unwrap()),
            request_ids: Mutex::new(VecDeque::new()),
            hardware,
            package,
            clips,
            profile_sha256: String::new(),
            profile_path,
            requests: Arc::new(Mutex::new(VecDeque::new())),
            flight: Recorder::open(&std::env::temp_dir(), "unified-policy-test", 1024 * 1024)
                .unwrap(),
        })
    }
    async fn call(app: &Arc<App>, method: &str, path: &str, payload: Value) -> (StatusCode, Value) {
        let body = payload.to_string();
        let request = HttpRequest::builder()
            .method(method)
            .uri(path)
            .header("Host", "localhost")
            .header("Content-Type", "application/json")
            .header("Content-Length", body.len())
            .body(Body::from(body))
            .unwrap();
        let response = router(app.clone()).oneshot(request).await.unwrap();
        let status = response.status();
        let bytes = to_bytes(response.into_body(), 32768).await.unwrap();
        (
            status,
            serde_json::from_slice(&bytes).unwrap_or(Value::Null),
        )
    }
    #[tokio::test]
    async fn unified_policy_session_shares_legacy_lease_and_does_not_renew_from_commands() {
        let app = offline_app();
        let (status, receipt) = call(
            &app,
            "POST",
            "/v1/robots/q1/control/sessions",
            json!({"client_id":"alice","sequence":"1"}),
        )
        .await;
        assert_eq!(status, StatusCode::OK);
        assert_eq!(receipt["accepted_sequence"], "1");
        let before = app.lease.lock().unwrap().last_input_at();
        assert!(app.lease.lock().unwrap().owns("alice", before));
        let (status, _) = call(
            &app,
            "POST",
            "/api/action",
            json!({"client_id":"bob","action":"heartbeat","sequence":1}),
        )
        .await;
        assert_eq!(status, StatusCode::CONFLICT);
        let (status, error) = call(
            &app,
            "POST",
            "/v1/robots/q1/control/sessions",
            json!({"client_id":"alice","sequence":"1"}),
        )
        .await;
        assert_eq!(status, StatusCode::CONFLICT);
        assert_eq!(error["error"]["code"], "stale_input");
        assert_eq!(app.lease.lock().unwrap().last_input_at(), before);
        let command = json!({"client_id":"alice","request_id":"stand-1","command":{"kind":"named_action","action_id":"q1.policy.stand"}});
        let (status, error) = call(&app, "POST", "/v1/robots/q1/commands", command).await;
        assert_eq!(status, StatusCode::CONFLICT);
        assert_eq!(error["error"]["code"], "precondition_failed");
        assert_eq!(app.lease.lock().unwrap().last_input_at(), before);
        assert!(!app.core.lock().unwrap().enabled);
        let (status, error) = call(&app, "GET", "/v1/robots/unknown/state", json!({})).await;
        assert_eq!(status, StatusCode::NOT_FOUND);
        assert_eq!(error["error"]["code"], "unknown_robot");
    }
    #[tokio::test]
    async fn unified_policy_stop_queues_real_disarm_and_reports_acceptance_only() {
        let app = offline_app();
        {
            let mut c = app.core.lock().unwrap();
            c.bridge.session = Some(42);
            c.enabled = true;
        }
        let command = json!({"client_id":"observer","request_id":"stop-1","command":{"kind":"protective_stop"}});
        let (status, receipt) = call(&app, "POST", "/v1/robots/q1/commands", command.clone()).await;
        assert_eq!(status, StatusCode::ACCEPTED);
        assert_eq!(receipt["physical_completion"], "unobserved");
        assert_eq!(app.core.lock().unwrap().phase, "HOLDING");
        assert!(matches!(
            app.requests.lock().unwrap().front(),
            Some(Request::Disarm { session: 42 })
        ));
        let (_, repeated) = call(&app, "POST", "/v1/robots/q1/commands", command).await;
        assert_eq!(repeated["duplicate"], true);
        assert_eq!(app.requests.lock().unwrap().len(), 1);
        let (legacy_status, legacy_receipt) = call(
            &app,
            "POST",
            "/api/action",
            json!({"client_id":"observer","request_id":"stop-1","action":"hold"}),
        )
        .await;
        assert_eq!(legacy_status, StatusCode::OK);
        assert_eq!(legacy_receipt["duplicate"], true);
        assert_eq!(app.requests.lock().unwrap().len(), 1);
        let (status, error) = call(
            &app,
            "POST",
            "/v1/robots/q1/commands",
            json!({"client_id":"observer","request_id":"stop-1","command":{"kind":"release"}}),
        )
        .await;
        assert_eq!(status, StatusCode::CONFLICT);
        assert_eq!(error["error"]["code"], "control_conflict");
        let (status, error) = call(&app,"POST","/v1/robots/q1/control/inputs",json!({"client_id":"observer","sequence":"2","input":{"source":"simulator","axes":[0.,0.,0.,0.],"buttons":[],"connected":true}})).await;
        assert_eq!(status, StatusCode::UNPROCESSABLE_ENTITY);
        assert_eq!(error["error"]["code"], "unsupported_capability");
    }
    #[tokio::test]
    async fn successful_command_retry_after_lease_expiry_only_returns_cached_receipt() {
        let app = offline_app();
        let (status, _) = call(
            &app,
            "POST",
            "/v1/robots/q1/control/sessions",
            json!({"client_id":"alice","sequence":"1"}),
        )
        .await;
        assert_eq!(status, StatusCode::OK);
        let command = json!({"client_id":"alice","request_id":"reset-once","command":{"kind":"named_action","action_id":"q1.policy.reset"}});
        let (status, _) = call(&app, "POST", "/v1/robots/q1/commands", command.clone()).await;
        assert_eq!(status, StatusCode::ACCEPTED);
        let renewed = app.lease.lock().unwrap().last_input_at();
        let generation = app.core.lock().unwrap().generation;
        let queue_len = app.requests.lock().unwrap().len();
        tokio::time::sleep(Duration::from_millis(650)).await;
        assert!(!app.lease.lock().unwrap().owns("alice", clock()));
        let (status, receipt) = call(&app, "POST", "/v1/robots/q1/commands", command).await;
        assert_eq!(status, StatusCode::ACCEPTED);
        assert_eq!(receipt["duplicate"], true);
        let (status, receipt) = call(
            &app,
            "POST",
            "/api/action",
            json!({"client_id":"alice","request_id":"reset-once","action":"reset"}),
        )
        .await;
        assert_eq!(status, StatusCode::OK);
        assert_eq!(receipt["duplicate"], true);
        let (status, _) = call(&app, "POST", "/v1/robots/q1/commands",
            json!({"client_id":"alice","request_id":"new-reset","command":{"kind":"named_action","action_id":"q1.policy.reset"}})).await;
        assert_eq!(status, StatusCode::CONFLICT);
        assert_eq!(app.lease.lock().unwrap().last_input_at(), renewed);
        assert_eq!(app.core.lock().unwrap().generation, generation);
        assert_eq!(app.requests.lock().unwrap().len(), queue_len);
    }
    #[tokio::test]
    async fn unified_policy_observation_and_commands_do_not_revive_expired_lease() {
        let app = offline_app();
        let old = clock() - 0.7;
        app.lease.lock().unwrap().renew("alice", 1, old).unwrap();
        let (_, session) = call(
            &app,
            "GET",
            "/v1/robots/q1/control/session?client_id=alice",
            json!({}),
        )
        .await;
        assert_eq!(session["active"], false);
        let (status,_)=call(&app,"POST","/v1/robots/q1/commands",json!({"client_id":"alice","request_id":"stand-expired","command":{"kind":"named_action","action_id":"q1.policy.stand"}})).await;
        assert_eq!(status, StatusCode::CONFLICT);
        assert_eq!(app.lease.lock().unwrap().last_input_at(), old);
        assert!(!app.core.lock().unwrap().enabled);
    }
}
