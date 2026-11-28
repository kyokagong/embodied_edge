//! PC operator setup and fixed local preview proxy. Browser drafts never grant control.
use axum::{
    http::{header, HeaderMap, StatusCode},
    response::{IntoResponse, Response},
    routing::{get, post},
    Json, Router,
};
use serde_json::json;

pub fn router(allowed_hosts: Vec<String>) -> Router {
    router_with_preview(allowed_hosts, Some("127.0.0.1:8773".parse().unwrap()))
        .expect("fixed loopback preview")
}
pub fn router_with_preview(
    allowed_hosts: Vec<String>,
    preview: Option<std::net::SocketAddr>,
) -> Result<Router, String> {
    if preview.is_some_and(|a| !a.ip().is_loopback() || a.port() == 0) {
        return Err("PICO preview must be a nonzero loopback endpoint".into());
    }
    let hosts = std::sync::Arc::new(allowed_hosts);
    let preview_hosts = hosts.clone();
    let recording_hosts = hosts.clone();
    let five_point_hosts = hosts.clone();
    let export_hosts = hosts.clone();
    let reconnect_hosts = hosts.clone();
    let calibration_hosts = hosts.clone();
    Ok(Router::new().route("/pico/setup",get({let h=hosts.clone();move|headers:HeaderMap|async move{asset(&h,&headers,include_str!(concat!(env!("CARGO_MANIFEST_DIR"),"/../../console-web/src/pico-setup.html")),"text/html; charset=utf-8")}}))
        .route("/pico/setup.js",get({let h=hosts.clone();move|headers:HeaderMap|async move{asset(&h,&headers,include_str!(concat!(env!("CARGO_MANIFEST_DIR"),"/../../console-web/src/components/pico-setup.js")),"text/javascript; charset=utf-8")}}))
        .route("/pico/setup.css",get({let h=hosts.clone();move|headers:HeaderMap|async move{asset(&h,&headers,include_str!(concat!(env!("CARGO_MANIFEST_DIR"),"/../../console-web/src/styles/pico-setup.css")),"text/css; charset=utf-8")}}))
        .route("/v1/inputs/pico/setup",get(move|headers:HeaderMap|{let h=hosts.clone();async move {
            if !host_ok(&h,&headers){return StatusCode::FORBIDDEN.into_response();}
            secure(Json(json!({"schema":"embodied.pico.setup/v1","draft_storage":"browser_local_storage","calibration_status":"draft_only","hardware_qualified":false,"robot_commands_available":false,"live_state_url":"/v1/inputs/mocap/state","preview_url":"/mocap","recording_control":"five_point_recording_endpoint","input_profile":"four_point_sdk_pelvis","canonical_input_profile":"pico-four-point-sdk-pelvis/v2","pelvis_origin":"sdk_estimated","preview_state_url":"/v2/mocap/preview"})).into_response())
        }}))
        .route("/v2/mocap/preview",get(move|headers:HeaderMap|{let h=preview_hosts.clone();async move{
            if !host_ok(&h,&headers){return StatusCode::FORBIDDEN.into_response();}
            let Some(address)=preview else{return secure((StatusCode::SERVICE_UNAVAILABLE,Json(json!({"error":"pico_preview_not_configured"}))).into_response());};
            match tokio::time::timeout(std::time::Duration::from_millis(700),fetch_preview(address)).await{
                Ok(Ok(v))=>secure(Json(v).into_response()),
                _=>secure((StatusCode::SERVICE_UNAVAILABLE,Json(json!({"error":"pico_preview_unavailable"}))).into_response())
            }
        }}))
        .route("/v2/mocap/preview/recording",post(move|headers:HeaderMap,body:axum::body::Bytes|{
            let hosts=recording_hosts.clone();
            async move { recording_action(&hosts, &headers, &body, preview, "/v2/mocap/preview/recording").await }
        }))
        .route(FIVE_POINT_RECORDING,post(move|headers:HeaderMap,body:axum::body::Bytes|{
            let hosts=five_point_hosts.clone();
            async move { recording_action(&hosts, &headers, &body, preview, FIVE_POINT_RECORDING).await }
        }))
        .route("/v2/mocap/preview/reconnect",post(move|headers:HeaderMap,body:axum::body::Bytes|{
            let hosts=reconnect_hosts.clone();
            async move { recording_action(&hosts, &headers, &body, preview, "/v2/mocap/preview/reconnect").await }
        }))
        .route(FIVE_POINT_EXPORT,get(move|headers:HeaderMap|{
            let hosts=export_hosts.clone();
            async move { export_five_points(&hosts, &headers, preview).await }
        }))
        .layer(axum::extract::DefaultBodyLimit::max(256))
        .route(
            "/v2/mocap/preview/calibration",
            post(move |headers: HeaderMap, body: axum::body::Bytes| {
                let hosts = calibration_hosts.clone();
                async move { calibration_action(&hosts, &headers, &body, preview).await }
            })
            .layer(axum::extract::DefaultBodyLimit::max(4096)),
        ))
}
const FIVE_POINT_RECORDING: &str = "/v2/mocap/preview/five-point/recording";
const FIVE_POINT_EXPORT: &str = "/v2/mocap/preview/five-point/export";

async fn calibration_action(
    hosts: &[String],
    headers: &HeaderMap,
    body: &[u8],
    preview: Option<std::net::SocketAddr>,
) -> Response {
    let origin = headers.get(header::ORIGIN).and_then(|v| v.to_str().ok());
    let authority = headers.get(header::HOST).and_then(|v| v.to_str().ok()).unwrap_or("");
    if !host_ok(hosts, headers) || origin != Some(format!("http://{authority}").as_str()) {
        return preview_error(StatusCode::FORBIDDEN, "same_origin_required");
    }
    if headers.get(header::CONTENT_TYPE).and_then(|v| v.to_str().ok())
        .and_then(|v| v.split(';').next()) != Some("application/json")
    {
        return preview_error(StatusCode::BAD_REQUEST, "json_required");
    }
    let Ok(value) = serde_json::from_slice::<serde_json::Value>(body) else {
        return preview_error(StatusCode::BAD_REQUEST, "invalid_calibration_payload");
    };
    let Some(action) = value.get("action").and_then(|v| v.as_str()) else {
        return preview_error(StatusCode::BAD_REQUEST, "invalid_calibration_action");
    };
    if !["auto_stand", "adjust"].contains(&action) {
        return preview_error(StatusCode::BAD_REQUEST, "invalid_calibration_action");
    }
    let Some(address) = preview else {
        return preview_error(StatusCode::SERVICE_UNAVAILABLE, "pico_preview_not_configured");
    };
    let payload = body.to_vec();
    let request = async move {
        let (response, _connection) = preview_request(
            address,
            "POST",
            "/v2/mocap/preview/calibration",
            axum::body::Body::from(payload),
        )
        .await?;
        let status = response.status();
        let value = preview_json(response).await?;
        if status == StatusCode::CONFLICT && value["error"].is_string() {
            return Ok((status, value));
        }
        Ok::<_, String>((StatusCode::OK, valid_preview(status, value)?))
    };
    match tokio::time::timeout(std::time::Duration::from_millis(2000), request).await {
        Ok(Ok((status, value))) => secure((status, Json(value)).into_response()),
        _ => preview_error(StatusCode::SERVICE_UNAVAILABLE, "pico_calibration_unavailable"),
    }
}

async fn recording_action(
    hosts: &[String],
    headers: &HeaderMap,
    body: &[u8],
    preview: Option<std::net::SocketAddr>,
    path: &'static str,
) -> Response {
    let origin = headers.get(header::ORIGIN).and_then(|v| v.to_str().ok());
    let authority = headers.get(header::HOST).and_then(|v| v.to_str().ok()).unwrap_or("");
    if !host_ok(hosts, headers) || origin != Some(format!("http://{authority}").as_str()) {
        return preview_error(StatusCode::FORBIDDEN, "same_origin_required");
    }
    if headers.get(header::CONTENT_TYPE).and_then(|v| v.to_str().ok())
        .and_then(|v| v.split(';').next()) != Some("application/json")
    {
        return preview_error(StatusCode::BAD_REQUEST, "json_required");
    }
    let Ok(action) = serde_json::from_slice::<RecordingAction>(body) else {
        return preview_error(StatusCode::BAD_REQUEST, "invalid_recording_action");
    };
    let valid_action = if path == "/v2/mocap/preview/reconnect" {
        action.action == "reconnect"
    } else {
        ["start", "stop"].contains(&action.action.as_str())
    };
    if !valid_action {
        return preview_error(StatusCode::BAD_REQUEST, "invalid_recording_action");
    }
    let Some(address) = preview else {
        return preview_error(StatusCode::SERVICE_UNAVAILABLE, "pico_preview_not_configured");
    };
    let payload = serde_json::to_vec(&action).expect("small recording action JSON");
    let request = async move {
        let (response, _connection) =
            preview_request(address, "POST", path, axum::body::Body::from(payload)).await?;
        let status = response.status();
        let value = preview_json(response).await?;
        if status == StatusCode::CONFLICT && value["error"].is_string() {
            return Ok((status, value));
        }
        Ok::<_, String>((StatusCode::OK, valid_preview(status, value)?))
    };
    match tokio::time::timeout(std::time::Duration::from_millis(1500), request).await {
        Ok(Ok((status, value))) => secure((status, Json(value)).into_response()),
        _ => preview_error(StatusCode::SERVICE_UNAVAILABLE, if path.ends_with("/reconnect") {
            "pico_reconnect_unavailable"
        } else { "pico_recording_unavailable" }),
    }
}

async fn export_five_points(
    hosts: &[String],
    headers: &HeaderMap,
    preview: Option<std::net::SocketAddr>,
) -> Response {
    if !host_ok(hosts, headers) || headers.get("sec-fetch-site").is_some_and(|v| v == "cross-site") {
        return preview_error(StatusCode::FORBIDDEN, "same_origin_required");
    }
    let Some(address) = preview else {
        return preview_error(StatusCode::SERVICE_UNAVAILABLE, "pico_preview_not_configured");
    };
    let request = preview_request(address, "GET", FIVE_POINT_EXPORT, axum::body::Body::empty());
    let Ok(Ok((response, connection))) =
        tokio::time::timeout(std::time::Duration::from_millis(1500), request).await
    else {
        return preview_error(StatusCode::SERVICE_UNAVAILABLE, "pico_recording_unavailable");
    };

    if response.status() == StatusCode::CONFLICT {
        return preview_error(StatusCode::CONFLICT, "five_point_export_unavailable");
    }
    let length = response.headers().get(header::CONTENT_LENGTH).and_then(|v| {
        v.to_str().ok()?.parse::<usize>().ok().filter(|n| *n > 0 && *n <= 64 * 1024 * 1024)?;
        Some(v.clone())
    });
    let disposition = response.headers().get(header::CONTENT_DISPOSITION).filter(|v| {
        v.to_str().is_ok_and(|text| text.starts_with("attachment; filename=\"pico-five-points-") && text.ends_with(".jsonl\""))
    }).cloned();
    let (Some(length), Some(disposition)) = (length, disposition) else {
        return preview_error(StatusCode::BAD_GATEWAY, "invalid_five_point_export");
    };
    if response.status() != StatusCode::OK
        || response.headers().get(header::CONTENT_TYPE).is_none_or(|v| v != "application/x-ndjson")
    {
        return preview_error(StatusCode::BAD_GATEWAY, "invalid_five_point_export");
    }
    // The response body owns the transfer. Closing the browser download drops its
    // upstream body, and the one-request PC connection closes when transfer ends.
    connection.detach();
    secure(([
        (header::CONTENT_TYPE, axum::http::HeaderValue::from_static("application/x-ndjson")),
        (header::CONTENT_LENGTH, length),
        (header::CONTENT_DISPOSITION, disposition),
    ], axum::body::Body::new(response.into_body())).into_response())
}

fn preview_error(status: StatusCode, error: &str) -> Response {
    secure((status, Json(json!({"error":error}))).into_response())
}

#[derive(serde::Serialize, serde::Deserialize)]
#[serde(deny_unknown_fields)]
struct RecordingAction {
    action: String,
}
struct PreviewConnection(Option<tokio::task::JoinHandle<()>>);
impl PreviewConnection {
    fn detach(mut self) {
        self.0.take();
    }
}
impl Drop for PreviewConnection {
    fn drop(&mut self) {
        if let Some(task) = &self.0 {
            task.abort();
        }
    }
}
async fn fetch_preview(address: std::net::SocketAddr) -> Result<serde_json::Value, String> {
    let (response, _connection) =
        preview_request(address, "GET", "/v2/mocap/preview", axum::body::Body::empty()).await?;
    let status = response.status();
    valid_preview(status, preview_json(response).await?)
}

async fn preview_request(
    address: std::net::SocketAddr,
    method: &'static str,
    path: &'static str,
    body: axum::body::Body,
) -> Result<(axum::http::Response<hyper::body::Incoming>, PreviewConnection), String> {
    use hyper_util::rt::TokioIo;
    let stream = tokio::net::TcpStream::connect(address)
        .await
        .map_err(|e| e.to_string())?;
    let (mut sender, connection) = hyper::client::conn::http1::handshake(TokioIo::new(stream))
        .await
        .map_err(|e| e.to_string())?;
    let connection = PreviewConnection(Some(tokio::spawn(async move {
        let _ = connection.await;
    })));
    let request = axum::http::Request::builder()
        .method(method)
        .uri(path)
        .header(header::HOST, address.to_string())
        .header(header::CONTENT_TYPE, "application/json")
        .body(body)
        .map_err(|e| e.to_string())?;
    let response = sender.send_request(request).await.map_err(|e| e.to_string())?;
    Ok((response, connection))
}

async fn preview_json(
    response: axum::http::Response<hyper::body::Incoming>,
) -> Result<serde_json::Value, String> {
    use http_body_util::BodyExt;
    let bytes = http_body_util::Limited::new(response.into_body(), 65536)
        .collect()
        .await
        .map_err(|e| e.to_string())?
        .to_bytes();
    serde_json::from_slice(&bytes).map_err(|e| e.to_string())
}

fn valid_preview(status: StatusCode, v: serde_json::Value) -> Result<serde_json::Value, String> {
    if status != StatusCode::OK
        || v["schema"] != "embodied.mocap.preview/v1"
        || v["motor_permission"] != false
        || v["teleop_ready"] != false
    {
        return Err("invalid_preview_state".into());
    }
    Ok(v)
}
fn host_ok(hosts: &[String], headers: &HeaderMap) -> bool {
    headers
        .get(header::HOST)
        .and_then(|x| x.to_str().ok())
        .and_then(|x| x.parse::<axum::http::uri::Authority>().ok())
        .is_some_and(|a| hosts.iter().any(|x| x == a.host().trim_matches(['[', ']'])))
}
fn secure(mut r: Response) -> Response {
    let h = r.headers_mut();
    h.insert(header::CACHE_CONTROL, "no-store".parse().unwrap());
    h.insert("X-Content-Type-Options", "nosniff".parse().unwrap());
    h.insert("Content-Security-Policy","default-src 'self'; script-src 'self'; style-src 'self'; connect-src 'self'; frame-ancestors 'none'; base-uri 'none'; form-action 'none'".parse().unwrap());
    r
}
fn asset(
    hosts: &[String],
    headers: &HeaderMap,
    text: &'static str,
    mime: &'static str,
) -> Response {
    if !host_ok(hosts, headers) {
        return StatusCode::FORBIDDEN.into_response();
    }
    secure(([(header::CONTENT_TYPE, mime)], text).into_response())
}

#[cfg(test)]
mod tests {
    use super::*;
    use axum::{
        body::{to_bytes, Body},
        http::Request,
    };
    use tower::ServiceExt;
    #[tokio::test]
    async fn routes_are_host_checked_and_draft_only() {
        for path in [
            "/pico/setup",
            "/pico/setup.js",
            "/pico/setup.css",
            "/v1/inputs/pico/setup",
        ] {
            let app = router(vec!["127.0.0.1".into()]);
            let response = app
                .clone()
                .oneshot(
                    Request::builder()
                        .uri(path)
                        .header("host", "evil.example")
                        .body(Body::empty())
                        .unwrap(),
                )
                .await
                .unwrap();
            assert_eq!(response.status(), StatusCode::FORBIDDEN);
            let response = app
                .oneshot(
                    Request::builder()
                        .uri(path)
                        .header("host", "127.0.0.1:8771")
                        .body(Body::empty())
                        .unwrap(),
                )
                .await
                .unwrap();
            assert_eq!(response.status(), StatusCode::OK);
            assert_eq!(response.headers()[header::CACHE_CONTROL], "no-store");
            assert!(response.headers().contains_key("content-security-policy"));
            let body = to_bytes(response.into_body(), 128 * 1024).await.unwrap();
            assert!(!body.is_empty());
            if path.ends_with("/setup") && path.starts_with("/v1/") {
                let state: serde_json::Value = serde_json::from_slice(&body).unwrap();
                assert_eq!(state["hardware_qualified"], false);
                assert_eq!(state["robot_commands_available"], false);
                assert_eq!(state["calibration_status"], "draft_only");
            }
        }
    }
    #[tokio::test]
    async fn no_calibration_write_route() {
        let response = router(vec!["localhost".into()])
            .oneshot(
                Request::builder()
                    .method("POST")
                    .uri("/v1/inputs/pico/setup")
                    .header("host", "localhost")
                    .body(Body::empty())
                    .unwrap(),
            )
            .await
            .unwrap();
        assert_eq!(response.status(), StatusCode::METHOD_NOT_ALLOWED);
    }

    #[tokio::test]
    async fn four_point_preview_proxy_is_fixed_bounded_and_host_checked() {
        assert!(router_with_preview(
            vec!["localhost".into()],
            Some("192.168.1.9:8773".parse().unwrap())
        )
        .is_err());
        let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let address = listener.local_addr().unwrap();
        let task = tokio::spawn(async move {
            use tokio::io::{AsyncReadExt, AsyncWriteExt};
            let (mut socket, _) = listener.accept().await.unwrap();
            let mut bytes = [0; 2048];
            let n = socket.read(&mut bytes).await.unwrap();
            let request = std::str::from_utf8(&bytes[..n]).unwrap();
            assert!(request.starts_with("GET /v2/mocap/preview HTTP/1.1"));
            let body = r#"{"schema":"embodied.mocap.preview/v1","motor_permission":false,"teleop_ready":false,"preview_available":false}"#;
            let response=format!("HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{}",body.len(),body);
            socket.write_all(response.as_bytes()).await.unwrap();
        });
        let app = router_with_preview(vec!["localhost".into()], Some(address)).unwrap();
        let response = app
            .clone()
            .oneshot(
                Request::builder()
                    .uri("/v2/mocap/preview")
                    .header("host", "evil.example")
                    .body(Body::empty())
                    .unwrap(),
            )
            .await
            .unwrap();
        assert_eq!(response.status(), StatusCode::FORBIDDEN);
        let response = app
            .oneshot(
                Request::builder()
                    .uri("/v2/mocap/preview?url=http://evil.example")
                    .header("host", "localhost:8771")
                    .body(Body::empty())
                    .unwrap(),
            )
            .await
            .unwrap();
        assert_eq!(response.status(), StatusCode::OK);
        assert_eq!(response.headers()[header::CACHE_CONTROL], "no-store");
        let body = to_bytes(response.into_body(), 65536).await.unwrap();
        assert_eq!(
            serde_json::from_slice::<serde_json::Value>(&body).unwrap()["motor_permission"],
            false
        );
        task.await.unwrap();
    }

    #[tokio::test]
    async fn five_point_export_streams_the_fixed_attachment() {
        use tokio::io::{AsyncReadExt, AsyncWriteExt};
        let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let address = listener.local_addr().unwrap();
        let task = tokio::spawn(async move {
            let (mut socket, _) = listener.accept().await.unwrap();
            let mut request = Vec::new();
            while !request.ends_with(b"\r\n\r\n") {
                request.push(socket.read_u8().await.unwrap());
            }
            assert!(request.starts_with(b"GET /v2/mocap/preview/five-point/export HTTP/1.1"));
            let body = b"{\"type\":\"end\"}\n";
            let headers = format!(
                "HTTP/1.1 200 OK\r\nContent-Type: application/x-ndjson\r\nContent-Length: {}\r\nContent-Disposition: attachment; filename=\"pico-five-points-fixture.jsonl\"\r\nConnection: close\r\n\r\n",
                body.len()
            );
            socket.write_all(headers.as_bytes()).await.unwrap();
            tokio::time::sleep(std::time::Duration::from_millis(20)).await;
            socket.write_all(body).await.unwrap();
        });
        let app = router_with_preview(vec!["localhost".into()], Some(address)).unwrap();
        let request = || Request::builder().uri(FIVE_POINT_EXPORT).header("host", "localhost:8771");
        let cross_site = request().header("sec-fetch-site", "cross-site").body(Body::empty()).unwrap();
        assert_eq!(app.clone().oneshot(cross_site).await.unwrap().status(), StatusCode::FORBIDDEN);
        let response = app.oneshot(request().body(Body::empty()).unwrap()).await.unwrap();
        assert_eq!(response.status(), StatusCode::OK);
        assert_eq!(response.headers()[header::CONTENT_TYPE], "application/x-ndjson");
        assert_eq!(
            response.headers()[header::CONTENT_DISPOSITION],
            "attachment; filename=\"pico-five-points-fixture.jsonl\""
        );
        assert_eq!(to_bytes(response.into_body(), 4096).await.unwrap(), "{\"type\":\"end\"}\n");
        task.await.unwrap();
    }

    #[tokio::test]
    async fn reconnect_proxy_only_accepts_same_origin_fixed_action() {
        for (origin, body, expected) in [
            ("http://evil.example", r#"{"action":"reconnect"}"#, StatusCode::FORBIDDEN),
            ("http://localhost:8771", r#"{"action":"start"}"#, StatusCode::BAD_REQUEST),
            ("http://localhost:8771", r#"{"action":"reconnect","command":"stand"}"#, StatusCode::BAD_REQUEST),
            ("http://localhost:8771", r#"{"action":"reconnect"}"#, StatusCode::SERVICE_UNAVAILABLE),
        ] {
            let request = Request::builder().method("POST").uri("/v2/mocap/preview/reconnect")
                .header("host","localhost:8771").header("origin",origin)
                .header("content-type","application/json").body(Body::from(body)).unwrap();
            let response = router_with_preview(vec!["localhost".into()],None).unwrap().oneshot(request).await.unwrap();
            assert_eq!(response.status(),expected);
        }
    }

    #[tokio::test]
    async fn recording_proxy_requires_same_origin_and_allows_only_fixed_actions() {
        for (origin, body, status) in [
            (None, r#"{"action":"start"}"#, StatusCode::FORBIDDEN),
            (
                Some("http://evil.example"),
                r#"{"action":"start"}"#,
                StatusCode::FORBIDDEN,
            ),
            (
                Some("http://localhost:8771"),
                r#"{"action":"start","directory":"/tmp/escape"}"#,
                StatusCode::BAD_REQUEST,
            ),
            (
                Some("http://localhost:8771"),
                r#"{"action":"capture"}"#,
                StatusCode::BAD_REQUEST,
            ),
        ] {
            let mut request = Request::builder()
                .method("POST")
                .uri("/v2/mocap/preview/recording")
                .header("host", "localhost:8771")
                .header("content-type", "application/json");
            if let Some(origin) = origin {
                request = request.header("origin", origin);
            }
            let response = router_with_preview(vec!["localhost".into()], None)
                .unwrap()
                .oneshot(request.body(Body::from(body)).unwrap())
                .await
                .unwrap();
            assert_eq!(response.status(), status);
        }
    }
}
