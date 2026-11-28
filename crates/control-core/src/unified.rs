//! HTTP adapters for the existing controllers. This module owns no device or lease.
pub mod mc;

use axum::{
    body::to_bytes,
    extract::Request,
    http::{header, HeaderMap, StatusCode},
    response::{IntoResponse, Response},
    Json,
};
use edge_core::control::*;
use serde::{de::DeserializeOwned, Serialize};
use std::time::Duration;

pub(crate) fn reply(status: StatusCode, value: impl Serialize) -> Response {
    let mut response = (status, Json(value)).into_response();
    response
        .headers_mut()
        .insert(header::CACHE_CONTROL, "no-store".parse().unwrap());
    response
        .headers_mut()
        .insert("X-Content-Type-Options", "nosniff".parse().unwrap());
    response
}
pub(crate) fn reject(status: StatusCode, code: ErrorCode, message: impl Into<String>) -> Response {
    reply(
        status,
        ApiError {
            schema: "embodied.error/v1",
            ok: false,
            error: ErrorDetail {
                code,
                message: message.into(),
            },
        },
    )
}
pub(crate) fn identity(robot_id: &str, controller: &'static str) -> Response {
    reply(
        StatusCode::OK,
        Identity {
            schema: "embodied.robot/v1",
            robot_id: robot_id.into(),
            robot_family: "q1",
            controller,
        },
    )
}
pub(crate) fn receipt(
    robot_id: &str,
    request_id: Option<String>,
    sequence: Option<Sequence>,
    duplicate: bool,
) -> Receipt {
    Receipt {
        schema: "embodied.receipt/v1",
        robot_id: robot_id.into(),
        accepted: true,
        request_id,
        accepted_sequence: sequence,
        duplicate,
        physical_completion: "unobserved",
    }
}
// Rejections are already-built HTTP responses on the cold path; callers return them directly.
#[allow(clippy::result_large_err)]
pub(crate) fn resource<'a>(path: &'a str, robot_id: &str) -> Result<&'a str, Response> {
    let Some(path) = path.strip_prefix("/v1/robots/") else {
        return Err(reject(
            StatusCode::NOT_FOUND,
            ErrorCode::NotFound,
            "Unknown API route",
        ));
    };
    let (id, resource) = path.split_once('/').unwrap_or((path, ""));
    if id != robot_id {
        return Err(reject(
            StatusCode::NOT_FOUND,
            ErrorCode::UnknownRobot,
            "Robot instance is not configured on this service",
        ));
    }
    Ok(resource)
}
pub(crate) fn client_query(request: &Request) -> Option<String> {
    axum::extract::Query::<std::collections::BTreeMap<String, String>>::try_from_uri(request.uri())
        .ok()?
        .0
        .remove("client_id")
}
// Keep the same direct HTTP-rejection convention as body() and the async adapters.
#[allow(clippy::result_large_err)]
pub(crate) fn check_write(headers: &HeaderMap, token: Option<&str>) -> Result<(), Response> {
    let host = headers
        .get(header::HOST)
        .and_then(|h| h.to_str().ok())
        .unwrap_or("");
    if headers.get(header::ORIGIN).is_some_and(|o| {
        o.to_str()
            .ok()
            .is_none_or(|o| o != format!("http://{host}") && o != format!("https://{host}"))
    }) {
        return Err(reject(
            StatusCode::FORBIDDEN,
            ErrorCode::Forbidden,
            "Origin is not allowed",
        ));
    }
    if let Some(expected) = token {
        let supplied = headers
            .get("X-Q1-Token")
            .and_then(|h| h.to_str().ok())
            .unwrap_or("");
        if supplied.len() != expected.len()
            || supplied
                .bytes()
                .zip(expected.bytes())
                .fold(0u8, |d, (a, b)| d | (a ^ b))
                != 0
        {
            return Err(reject(
                StatusCode::FORBIDDEN,
                ErrorCode::Forbidden,
                "Missing or invalid operator token",
            ));
        }
    }
    Ok(())
}
pub(crate) async fn body<T: DeserializeOwned>(request: Request) -> Result<T, Response> {
    let headers = request.headers();
    if !headers
        .get(header::CONTENT_TYPE)
        .and_then(|h| h.to_str().ok())
        .is_some_and(|v| {
            v.split(';')
                .next()
                .unwrap_or("")
                .trim()
                .eq_ignore_ascii_case("application/json")
        })
    {
        return Err(reject(
            StatusCode::UNSUPPORTED_MEDIA_TYPE,
            ErrorCode::InvalidRequest,
            "JSON required",
        ));
    }
    let size = headers
        .get(header::CONTENT_LENGTH)
        .and_then(|h| h.to_str().ok())
        .and_then(|s| s.parse::<usize>().ok())
        .unwrap_or(0);
    if size == 0 || size > 32768 {
        return Err(reject(
            if size > 32768 {
                StatusCode::PAYLOAD_TOO_LARGE
            } else {
                StatusCode::BAD_REQUEST
            },
            ErrorCode::InvalidRequest,
            "Invalid request length",
        ));
    }
    let bytes =
        match tokio::time::timeout(Duration::from_secs(3), to_bytes(request.into_body(), 32768))
            .await
        {
            Ok(Ok(bytes)) => bytes,
            _ => {
                return Err(reject(
                    StatusCode::BAD_REQUEST,
                    ErrorCode::InvalidRequest,
                    "Request body timed out or exceeded limit",
                ))
            }
        };
    serde_json::from_slice(&bytes).map_err(|e| {
        reject(
            StatusCode::BAD_REQUEST,
            ErrorCode::InvalidRequest,
            format!("Invalid typed request: {e}"),
        )
    })
}
pub(crate) fn admission_error(message: String) -> Response {
    let code =
        if message.contains("重复") || message.contains("倒序") || message.contains("心跳序号过期")
        {
            ErrorCode::StaleInput
        } else if message.contains("另一")
            || message.contains("未持有")
            || message.contains("request_id")
        {
            ErrorCode::ControlConflict
        } else {
            ErrorCode::PreconditionFailed
        };
    reject(StatusCode::CONFLICT, code, message)
}
pub(crate) fn actions(robot_id: &str, prefix: &str, names: &[&str]) -> Response {
    reply(
        StatusCode::OK,
        ActionCatalog {
            schema: "embodied.actions/v1",
            robot_id: robot_id.into(),
            actions: names
                .iter()
                .map(|name| ActionDescriptor {
                    action_id: format!("{prefix}.{name}"),
                    capability: "motion.named@1",
                    requires_clip: *name == "play_motion",
                    supervised: true,
                })
                .collect(),
        },
    )
}
