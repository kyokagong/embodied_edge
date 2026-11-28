//! Explicit console exposure, with one concrete browser authority.
use axum::{
    extract::Request,
    http::{HeaderMap, StatusCode},
    middleware::{self, Next},
    response::IntoResponse,
    Router,
};
use std::{net::IpAddr, sync::Arc};

#[derive(Clone)]
pub struct ConsoleAccess {
    authority: String,
    host: String,
    loopback_forwarding: bool,
    allow_any_host: bool,
}
impl ConsoleAccess {
    pub fn new(authority: String, allow_remote: bool) -> Result<Self, String> {
        let parsed = authority
            .parse::<axum::http::uri::Authority>()
            .map_err(|_| "invalid console authority")?;
        if parsed.port_u16().is_none_or(|port| port == 0) {
            return Err("console authority needs a nonzero port".into());
        }
        let host = parsed.host().trim_matches(['[', ']']).to_string();
        if host != "localhost" {
            let ip: IpAddr = host
                .parse()
                .map_err(|_| "console authority must be a literal address")?;
            if ip.is_unspecified()
                || ip.is_multicast()
                || ip == IpAddr::V4(std::net::Ipv4Addr::BROADCAST)
            {
                return Err("console authority requires a concrete unicast address".into());
            }
            if !ip.is_loopback() && !allow_remote {
                return Err("remote console requires --allow-remote".into());
            }
        }
        Ok(Self { authority, host, loopback_forwarding: false, allow_any_host: false })
    }
    pub fn allowed_hosts(&self) -> Vec<String> {
        vec![self.host.clone()]
    }
    pub fn peer_url(&self, port: u16, path: &str) -> String {
        let host = if self.host.contains(':') {
            format!("[{}]", self.host)
        } else {
            self.host.clone()
        };
        format!("http://{host}:{port}{path}")
    }
    pub fn with_loopback_forwarding(mut self) -> Self {self.loopback_forwarding=true;self}
    pub fn with_any_host(mut self) -> Self {self.allow_any_host=true;self}
    fn allows(&self, headers: &HeaderMap) -> bool {
        allows_authority_ex(&self.authority,headers,self.loopback_forwarding,self.allow_any_host)
    }
    pub fn protect(&self, router: Router) -> Router {
        let access = Arc::new(self.clone());
        router.layer(middleware::from_fn(move |request: Request, next: Next| {
            let allowed = access.allows(request.headers());
            async move {
                if !allowed {
                    return (
                        StatusCode::FORBIDDEN,
                        [("Cache-Control", "no-store")],
                        "console host or origin rejected",
                    )
                        .into_response();
                }
                next.run(request).await
            }
        }))
    }
}

/// Forwarded consoles still require a literal loopback Host and an exact same Origin,
/// unless `allow_any_host` is explicitly enabled for an unrestricted `--allow-remote` listener.
pub(crate) fn allows_authority(authority:&str,headers:&HeaderMap,forwarded:bool)->bool {
    allows_authority_ex(authority, headers, forwarded, false)
}

pub(crate) fn allows_authority_ex(authority:&str,headers:&HeaderMap,forwarded:bool,allow_any_host:bool)->bool {
    let Some(host)=headers.get("host").and_then(|v|v.to_str().ok()) else{return false;};
    let valid_host = host.parse::<axum::http::uri::Authority>().ok();
    let loopback=valid_host.as_ref().is_some_and(|a|a.port_u16().is_some_and(|p|p>0)&&(a.host()=="localhost"||a.host().trim_matches(['[',']']).parse::<IpAddr>().is_ok_and(|ip|ip.is_loopback())));
    let host_ok = host==authority || (forwarded && loopback) || (allow_any_host && valid_host.is_some());
    host_ok && headers.get("origin").is_none_or(|v|v.to_str().ok().is_some_and(|o|o==format!("http://{host}")||o==format!("https://{host}")))
}

#[cfg(test)]
mod forwarding_tests {
 use super::*;
 #[test]fn forwarded_loopback_requires_explicit_opt_in_and_exact_origin(){
 let mut h=HeaderMap::new();h.insert("host","localhost:61854".parse().unwrap());h.insert("origin","http://localhost:61854".parse().unwrap());
 assert!(!allows_authority("127.0.0.1:8772",&h,false));assert!(allows_authority("127.0.0.1:8772",&h,true));
 h.insert("origin","http://evil.example".parse().unwrap());assert!(!allows_authority("127.0.0.1:8772",&h,true));
 h.insert("host","evil.example:61854".parse().unwrap());h.remove("origin");assert!(!allows_authority("127.0.0.1:8772",&h,true));
 }
 #[test]fn any_host_mode_accepts_remote_ips_with_same_origin(){
 let mut h=HeaderMap::new();h.insert("host","192.168.54.58:8772".parse().unwrap());
 assert!(allows_authority_ex("127.0.0.1:8772",&h,true,true));
 h.insert("origin","http://192.168.54.58:8772".parse().unwrap());
 assert!(allows_authority_ex("127.0.0.1:8772",&h,true,true));
 h.insert("origin","http://evil.example".parse().unwrap());
 assert!(!allows_authority_ex("127.0.0.1:8772",&h,true,true));
 }
}
