//! Read-only trial preparation; intentionally no activation or command route.
use crate::blinkmorph::ControlService;
use axum::{
    extract::State,
    http::{header, HeaderMap, StatusCode},
    response::{IntoResponse, Response},
    routing::get,
    Json, Router,
};
use serde_json::json;
use std::{
    path::PathBuf,
    time::{SystemTime, UNIX_EPOCH},
};
#[derive(Clone)]
struct TrialState {
    service: ControlService,
    profile: Option<PathBuf>,
    cache: Option<PathBuf>,
}
fn secure(mut r: Response) -> Response {
    r.headers_mut()
        .insert(header::CACHE_CONTROL, "no-store".parse().unwrap());
    r.headers_mut()
        .insert("x-content-type-options", "nosniff".parse().unwrap());
    r.headers_mut().insert("content-security-policy","default-src 'self'; script-src 'self'; style-src 'self'; connect-src 'self'; frame-ancestors 'none'; base-uri 'none'; form-action 'none'".parse().unwrap());
    r
}
fn forbidden() -> Response {
    secure((StatusCode::FORBIDDEN, Json(json!({"error":"forbidden"}))).into_response())
}
async fn status(State(s): State<TrialState>, h: HeaderMap) -> Response {
    if !s.service.authorized(&h) {
        return forbidden();
    }
    let now = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|t| t.as_millis().min(u64::MAX as u128) as u64)
        .unwrap_or(0);
    secure(
        Json(crate::q1_trial::read(
            s.profile.as_deref(),
            s.cache.as_deref(),
            now,
        ))
        .into_response(),
    )
}
async fn page(State(s): State<TrialState>, h: HeaderMap) -> Response {
    if !s.service.host_ok(&h) {
        return forbidden();
    }
    let html = include_str!(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../console-web/src/trial.html"
    ))
    .replace("__CONTROL_TOKEN__", s.service.token());
    secure(([(header::CONTENT_TYPE, "text/html; charset=utf-8")], html).into_response())
}
async fn script(State(s): State<TrialState>, h: HeaderMap) -> Response {
    if !s.service.host_ok(&h) {
        return forbidden();
    }
    secure(
        (
            [(header::CONTENT_TYPE, "text/javascript; charset=utf-8")],
            include_str!(concat!(
                env!("CARGO_MANIFEST_DIR"),
                "/../../console-web/src/components/trial.js"
            )),
        )
            .into_response(),
    )
}
pub fn router(service: ControlService, profile: Option<PathBuf>, cache: Option<PathBuf>) -> Router {
    Router::new()
        .route("/v1/robots/q1/trial", get(status))
        .route("/trial", get(page))
        .route("/trial.js", get(script))
        .with_state(TrialState {
            service,
            profile,
            cache,
        })
}
