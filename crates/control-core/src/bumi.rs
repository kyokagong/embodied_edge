//! Bumi telemetry projection only. All pages and business commands use ControlService.
use crate::blinkmorph::ControlService;
use axum::{
    extract::State,
    http::{HeaderMap, StatusCode},
    response::{IntoResponse, Response},
    routing::get,
    Json, Router,
};
use serde_json::json;
pub fn router(service: ControlService) -> Router {
    Router::new()
        .route("/api/bumi/status", get(telemetry))
        .route("/v1/robots/bumi/telemetry", get(telemetry))
        .with_state(service)
}
async fn telemetry(State(s): State<ControlService>, headers: HeaderMap) -> Response {
    if !s.host_ok(&headers) {
        return (StatusCode::FORBIDDEN, Json(json!({"error":"forbidden"}))).into_response();
    }
    let b = s.telemetry_snapshot();
    Json(json!({"schema":"embodied.robot.telemetry/v1","robot_id":"bumi","feedback":b.metrics["feedback"],"inference":b.latest_inference,"source":b.source,"runtime_read_only":b.runtime_read_only,"execution_available":b.execution_available,"published":b.metrics["published"],"mode":b.mode,"task":b.task,"phase":b.phase,"blockers":b.blockers})).into_response()
}
