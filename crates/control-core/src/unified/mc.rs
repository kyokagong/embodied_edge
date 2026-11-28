//! Q1 factory MC facade. Every write enters the existing Controller.
use super::*;
use crate::server::App;
use axum::http::Method;
use edge_core::{
    capability::{Capability, Condition},
    compat::q1::mc::monotonic,
};
use serde_json::{json, Value};

const ACTIONS: &[&str] = &["calibrate", "enable", "stand", "walk", "clear_fault"];

fn session(app: &App, state: &Value, client: Option<&str>) -> SessionStatus {
    let age = state["input"]["age_ms"].as_f64();
    let timeout = state["input"]["timeout_ms"].as_f64().unwrap_or(0.);
    let active = age.is_some_and(|a| a <= timeout);
    SessionStatus {
        schema: "embodied.control_session/v1",
        robot_id: app.robot_id.clone(),
        active,
        authorized: active
            && client.is_some_and(|id| state["input"]["client_id"].as_str() == Some(id)),
        timeout_ms: timeout as u32,
        input_sequence: state["input"]["sequence"].as_u64().map(Sequence),
        input_age_ms: age,
    }
}
fn capabilities(app: &App, state: &Value, client: Option<&str>) -> Response {
    let control = session(app, state, client);
    let available = state["robot"]["connected"] == true
        && state["robot"]["joints_age_s"].as_f64().is_some_and(|a| {
            a >= 0.
                && a * 1000.
                    <= state["limits"]["feedback_timeout_ms"]
                        .as_f64()
                        .unwrap_or(0.)
        })
        && state["robot"]["fault"].is_null()
        && state["mode"] != "fault";
    let condition = |value, reason| {
        if value {
            Condition::yes()
        } else {
            Condition::no(reason)
        }
    };
    let mut catalog = Vec::new();
    for id in ["motion.named@1", "motion.drive_normalized@1"] {
        catalog.push(Capability {
            id: id.into(),
            supported: Condition::yes(),
            qualified: Condition::no("hardware_qualification_not_reported"),
            enabled: Condition::yes(),
            available: condition(available, "feedback_unavailable"),
            authorized: condition(control.authorized, "operator_input_required"),
        });
    }
    for id in [
        "teleop.full_body@1",
        "motion.velocity@1",
        "expression.play@1",
        "speech.input@1",
        "speech.output@1",
        "control.emergency_stop@1",
    ] {
        catalog.push(Capability {
            id: id.into(),
            supported: Condition::no("provider_not_implemented"),
            qualified: Condition::no("not_verified"),
            enabled: Condition::no("disabled"),
            available: Condition::no("unavailable"),
            authorized: Condition::no("unavailable"),
        });
    }
    reply(
        StatusCode::OK,
        CapabilityCatalog {
            schema: "embodied.capabilities/v1",
            robot_id: app.robot_id.clone(),
            capabilities: catalog,
        },
    )
}
pub(crate) async fn handle(app: &App, request: Request) -> Response {
    let path = request.uri().path().to_owned();
    let resource = match resource(&path, &app.robot_id) {
        Ok(r) => r,
        Err(e) => return e,
    };
    if request.method() == Method::GET {
        let client = client_query(&request);
        let state = app
            .controller
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .state(monotonic());
        return match resource {
            "" => identity(&app.robot_id, "q1.mc"),
            "state" => reply(
                StatusCode::OK,
                RobotStatus {
                    schema: "embodied.robot_state/v1",
                    robot_id: app.robot_id.clone(),
                    controller: "q1.mc",
                    phase: state["mode"].as_str().unwrap_or("unknown").into(),
                    platform_motion_authorized: state["enabled"] == true,
                    hardware_mode: state["robot"]["action"].as_str().map(String::from),
                    hardware_connected: state["robot"]["connected"] == true,
                    feedback_age_ms: state["robot"]["joints_age_s"]
                        .as_f64()
                        .map(|age| age * 1000.),
                    fault: state["robot"]["fault"]
                        .as_str()
                        .or_else(|| {
                            if state["mode"] == "fault" {
                                state["status"].as_str()
                            } else {
                                None
                            }
                        })
                        .map(String::from),
                    control: session(app, &state, client.as_deref()),
                },
            ),
            "control/session" => reply(StatusCode::OK, session(app, &state, client.as_deref())),
            "capabilities" => capabilities(app, &state, client.as_deref()),
            "actions" => actions(&app.robot_id, "q1.mc", ACTIONS),
            _ => reject(
                StatusCode::NOT_FOUND,
                ErrorCode::NotFound,
                "Unknown API route",
            ),
        };
    }
    if request.method() != Method::POST {
        return reject(
            StatusCode::METHOD_NOT_ALLOWED,
            ErrorCode::MethodNotAllowed,
            "POST required",
        );
    }
    if let Err(e) = check_write(request.headers(), Some(&app.token)) {
        return e;
    }
    match resource {
        "control/sessions" => {
            let value: SessionRequest = match body(request).await {
                Ok(v) => v,
                Err(e) => return e,
            };
            let Some(input) = value.input else {
                return reject(
                    StatusCode::UNPROCESSABLE_ENTITY,
                    ErrorCode::UnsupportedCapability,
                    "MC session renewal requires an actual normalized input sample",
                );
            };
            input_call(
                app,
                InputRequest {
                    client_id: value.client_id,
                    sequence: value.sequence,
                    input,
                },
            )
        }
        "control/inputs" => {
            let value = match body(request).await {
                Ok(v) => v,
                Err(e) => return e,
            };
            input_call(app, value)
        }
        "commands" => {
            let value: CommandRequest = match body(request).await {
                Ok(v) => v,
                Err(e) => return e,
            };
            if !valid_client_id(&value.client_id) || !valid_client_id(&value.request_id) {
                return reject(
                    StatusCode::BAD_REQUEST,
                    ErrorCode::InvalidRequest,
                    "Invalid client_id or request_id",
                );
            }
            let name = match &value.command {
                Command::ProtectiveStop => "stop",
                Command::Release => "disable",
                Command::NamedAction { action_id, clip_id } => {
                    if clip_id.is_some() {
                        return reject(
                            StatusCode::BAD_REQUEST,
                            ErrorCode::InvalidRequest,
                            "MC actions do not accept a clip_id",
                        );
                    }
                    match action_id.strip_prefix("q1.mc.") {
                        Some(name) if ACTIONS.contains(&name) => name,
                        _ => {
                            return reject(
                                StatusCode::UNPROCESSABLE_ENTITY,
                                ErrorCode::UnsupportedCapability,
                                "Unknown or unsupported action",
                            )
                        }
                    }
                }
                _ => {
                    return reject(
                        StatusCode::UNPROCESSABLE_ENTITY,
                        ErrorCode::UnsupportedCapability,
                        "This controller has no implementation for this command",
                    )
                }
            };
            // Serialize deduplication with the real state transition; never refresh input here.
            let mut core = app.controller.lock().unwrap_or_else(|e| e.into_inner());
            let mut ids = app
                .unified_requests
                .lock()
                .unwrap_or_else(|e| e.into_inner());
            if let Some(old) = ids
                .iter()
                .find(|old| old.client_id == value.client_id && old.request_id == value.request_id)
            {
                return if old == &value {
                    reply(
                        StatusCode::ACCEPTED,
                        receipt(&app.robot_id, Some(value.request_id), None, true),
                    )
                } else {
                    reject(
                        StatusCode::CONFLICT,
                        ErrorCode::ControlConflict,
                        "request_id already identifies a different command",
                    )
                };
            }
            match core.action(name, Some(&value.client_id), monotonic()) {
                Ok(()) => {
                    if ids.len() >= 128 {
                        ids.pop_front();
                    }
                    ids.push_back(value.clone());
                    reply(
                        StatusCode::ACCEPTED,
                        receipt(&app.robot_id, Some(value.request_id), None, false),
                    )
                }
                Err(e) => admission_error(e),
            }
        }
        _ => reject(
            StatusCode::NOT_FOUND,
            ErrorCode::NotFound,
            "Unknown API route",
        ),
    }
}
fn input_call(app: &App, value: InputRequest) -> Response {
    if !valid_client_id(&value.client_id)
        || value.input.buttons.len() > 17
        || value
            .input
            .axes
            .iter()
            .any(|v| !v.is_finite() || v.abs() > 1.)
    {
        return reject(
            StatusCode::BAD_REQUEST,
            ErrorCode::InvalidRequest,
            "Invalid client_id or normalized input dimensions/range",
        );
    }
    let payload = json!({"client_id":value.client_id,"sequence":value.sequence.0,"source":value.input.source,"axes":value.input.axes,"buttons":value.input.buttons,"connected":value.input.connected});
    let mut core = app.controller.lock().unwrap_or_else(|e| e.into_inner());
    let now = monotonic();
    let result = core.input(&payload, now);
    if result.is_ok() {
        let observed = core.state(now);
        if observed["input"]["client_id"] != payload["client_id"]
            || observed["input"]["source"] != payload["source"]
            || observed["input"]["sequence"] != payload["sequence"]
        {
            return reject(StatusCode::CONFLICT,ErrorCode::PreconditionFailed,"Disconnected input did not match the current owner/source; sequence was not accepted");
        }
    }
    match result {
        Ok(()) => reply(
            StatusCode::OK,
            receipt(&app.robot_id, None, Some(value.sequence), false),
        ),
        Err(e) => admission_error(e),
    }
}
