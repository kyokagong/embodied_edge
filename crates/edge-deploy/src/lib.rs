mod sdk_stack;
mod schema;
pub mod software_stack;
pub use schema::Deployment;
use serde::Serialize;
use std::{
    collections::{BTreeMap, BTreeSet},
    path::{Component, Path},
};

pub const MAX_CONFIG_BYTES: usize = 1_048_576;

#[derive(Debug, Serialize)]
pub struct Plan {
    pub executable: bool,
    pub robot_id: String,
    pub startup_order: Vec<String>,
    pub blockers: Vec<String>,
}
fn identifier(s: &str) -> bool {
    !s.is_empty()
        && s.len() <= 100
        && s.bytes()
            .all(|c| c.is_ascii_alphanumeric() || b"_-".contains(&c))
}
fn relative(s: &str) -> bool {
    !s.is_empty()
        && !s.contains('\\')
        && Path::new(s)
            .components()
            .all(|c| matches!(c, Component::Normal(_)))
}
fn network_socket(address: &str, scheme: &str) -> Option<(String, u16)> {
    let uri = address.parse::<http::Uri>().ok()?;
    if uri.scheme_str()? != scheme {
        return None;
    }
    let authority = uri.authority()?;
    let host = authority.host();
    if host.is_empty() || authority.as_str().contains('@') {
        return None;
    }
    let suffix = authority.as_str().strip_prefix(host)?;
    let port = if suffix.is_empty() {
        if scheme == "ws" {
            80
        } else {
            443
        }
    } else {
        suffix.strip_prefix(':')?.parse::<u16>().ok()?
    };
    if port == 0 {
        return None;
    }
    Some((host.into(), port))
}
fn loopback_socket(address: &str) -> Option<std::net::SocketAddr> {
    let socket = address.parse::<std::net::SocketAddr>().ok()?;
    (socket.ip().is_loopback() && socket.port() > 0).then_some(socket)
}
fn websocket_socket(address: &str) -> Option<std::net::SocketAddr> {
    let (host, port) = network_socket(address, "ws")?;
    loopback_socket(&format!("{host}:{port}"))
}
impl Deployment {
    pub fn parse(input: &str) -> Result<Self, String> {
        if input.len() > MAX_CONFIG_BYTES {
            return Err("configuration exceeds 1 MiB".into());
        }
        // Default parser budgets bound depth/aliases; duplicate keys are errors, including map entries.
        serde_saphyr::from_str(input).map_err(|e| e.to_string())
    }
    pub fn validate_topology(&self) -> Result<(), Vec<String>> {
        let mut e = Vec::new();
        if self.api_version != "embodied.edge/v1alpha1" || self.kind != "DeploymentPlan" {
            e.push("unsupported deployment schema".into());
        }
        if !identifier(&self.robot.id) || !identifier(&self.metadata.name) {
            e.push("invalid robot_id or deployment name".into());
        }
        if !["design", "deployment"].contains(&self.metadata.purpose.as_str()) {
            e.push("unknown purpose".into());
        }
        if self.robot.auto_arm || self.lifecycle.automatic_motion_resume {
            e.push("automatic motion authorization is prohibited".into());
        }
        if self.robot.control_placement != "local" {
            e.push("remote control loop is not supported".into());
        }
        if self.hosts.is_empty() || self.services.is_empty() {
            e.push("hosts and services must not be empty".into());
        }
        for (name, h) in &self.hosts {
            if !identifier(name)
                || !["aarch64", "x86_64"].contains(&h.architecture.as_str())
                || !["systemd", "compose"].contains(&h.supervisor.as_str())
            {
                e.push(format!("invalid host: {name}"));
            }
        }
        let mut addresses = BTreeSet::new();
        let mut runtime_hosts = BTreeSet::new();
        let mut runtimes = 0;
        let mut controllers = 0;
        for (name, s) in &self.services {
            if !identifier(name) || !self.hosts.contains_key(&s.host) {
                e.push(format!("unknown host or invalid service: {name}"));
            }
            if ![
                "robot-runtime",
                "policy-runner",
                "control-core",
                "console-web",
                "mocap-service-receive",
                "mocap-service-capture",
                "interaction-provider",
            ]
            .contains(&s.role.as_str())
            {
                e.push(format!("unknown role: {name}"));
            }
            if s.role == "robot-runtime" {
                runtimes += 1;
                runtime_hosts.insert(&s.host);
            }
            if s.role == "control-core" {
                controllers += 1;
            }
            if s.provider.is_empty() {
                e.push(format!("missing provider: {name}"));
            }
            for dep in &s.depends_on {
                if !self.services.contains_key(dep) {
                    e.push(format!("unknown dependency: {name} -> {dep}"));
                }
            }
            for p in [&s.package, &s.scene_package, &s.input_package]
                .into_iter()
                .flatten()
            {
                if !self.packages.contains_key(p) {
                    e.push(format!("unknown package: {name} -> {p}"));
                }
            }
            if let Some(r) = &s.resources {
                if r.inference_threads.is_some_and(|n| n == 0 || n > 64)
                    || r.max_frame_bytes.is_some_and(|n| n == 0 || n > 1_048_576)
                    || r.max_queued_frames.is_some_and(|n| n == 0 || n > 4096)
                {
                    e.push(format!("invalid resource limit: {name}"));
                }
            }
            if let Some(r) = &s.restart {
                if r.initial_state != "control_unarmed" || r.max_attempts > 100 {
                    e.push(format!("invalid restart policy: {name}"));
                }
            }
            for (key, ep) in s.provides.iter().flatten() {
                if !identifier(key)
                    || !ep.protocol.starts_with("embodied.")
                    || !ep.protocol.ends_with("/v1")
                    || ep.codecs.is_empty()
                    || ep
                        .codecs
                        .iter()
                        .any(|c| !["json", "protobuf"].contains(&c.as_str()))
                {
                    e.push(format!("invalid endpoint contract: {name}.{key}"));
                }
                let address_ok = match ep.transport.as_str() {
                    "unix" => Path::new(&ep.address).is_absolute(),
                    "https" => network_socket(&ep.address, "https").is_some(),
                    "wss" => network_socket(&ep.address, "wss").is_some(),
                    "websocket-over-ssh" => {
                        websocket_socket(&ep.address).is_some() && ep.tunnel.is_some()
                    }
                    _ => false,
                };
                if !address_ok {
                    e.push(format!("invalid transport/address: {name}.{key}"));
                }
                if !addresses.insert((&s.host, &ep.address)) {
                    e.push(format!("duplicate endpoint address: {name}.{key}"));
                }
                if let Some(auth) = &ep.authentication {
                    if !self.credentials.contains_key(auth) {
                        e.push(format!("unknown credential: {name}.{key}"));
                    }
                }
                if let Some(tunnel) = &ep.tunnel {
                    if self
                        .tunnels
                        .get(tunnel)
                        .is_none_or(|t| t.server_host != s.host)
                    {
                        e.push(format!("invalid tunnel reference: {name}.{key}"));
                    }
                }
            }
        }
        if runtimes != 1 || controllers != 1 {
            e.push("exactly one runtime and one control-core are required per robot".into());
        }
        for (name, s) in &self.services {
            if s.role == "policy-runner" && !runtime_hosts.contains(&s.host) {
                e.push(format!("policy must be local to runtime: {name}"));
            }
        }
        let mut ids = BTreeSet::new();
        for c in &self.connections {
            if !identifier(&c.id) || !ids.insert(&c.id) {
                e.push(format!("invalid or duplicate connection: {}", c.id));
            }
            let Some((target, key)) = c.to.split_once('.') else {
                e.push(format!("invalid endpoint: {}", c.to));
                continue;
            };
            let Some(source) = self.services.get(&c.from) else {
                e.push(format!("unknown source: {}", c.from));
                continue;
            };
            let Some(dest) = self.services.get(target) else {
                e.push(format!("unknown target: {target}"));
                continue;
            };
            let Some(ep) = dest.provides.as_ref().and_then(|m| m.get(key)) else {
                e.push(format!("unknown endpoint: {}", c.to));
                continue;
            };
            if ep.protocol != c.protocol || !ep.codecs.contains(&c.codec) {
                e.push(format!("protocol/codec mismatch: {}", c.id));
            }
            if ep.transport == "websocket-over-ssh" {
                let matches = ep
                    .tunnel
                    .as_ref()
                    .and_then(|name| self.tunnels.get(name))
                    .is_some_and(|t| {
                        t.client_host == source.host
                            && t.server_host == dest.host
                            && websocket_socket(&ep.address).is_some_and(|socket| {
                                Some(socket) == loopback_socket(&t.remote_bind)
                            })
                    });
                if !matches {
                    e.push(format!("tunnel consumer/receiver mismatch: {}", c.id));
                }
            }
            if ep.transport == "unix" && source.host != dest.host {
                e.push(format!("cross-host Unix connection: {}", c.id));
            }
            if source.required && !dest.required && c.optional != Some(true) {
                e.push(format!(
                    "required consumer needs optional connection: {}",
                    c.id
                ));
            }
            if ![
                "latest-valid",
                "bounded-rpc",
                "request-idempotent",
                "bounded-events",
            ]
            .contains(&c.delivery.as_str())
            {
                e.push(format!("unknown delivery policy: {}", c.id));
            }
        }
        for (name, t) in &self.tunnels {
            if !self.hosts.contains_key(&t.client_host)
                || !self.hosts.contains_key(&t.server_host)
                || !self.credentials.contains_key(&t.credential_ref)
                || !t.reconnect_starts_new_stream
            {
                e.push(format!("invalid tunnel: {name}"));
            }
            if loopback_socket(&t.local_bind).is_none() || loopback_socket(&t.remote_bind).is_none()
            {
                e.push(format!("tunnel must bind loopback: {name}"));
            }
        }
        for (name, c) in &self.credentials {
            if !["local-secret-file", "service-managed-session"].contains(&c.source.as_str())
                || (c.source == "local-secret-file"
                    && !c
                        .path
                        .as_deref()
                        .is_some_and(|p| Path::new(p).is_absolute()))
            {
                e.push(format!("invalid credential reference: {name}"));
            }
        }
        for state in self.features.values() {
            if !["disabled", "enabled-if-supported", "enabled-if-qualified"]
                .contains(&state.as_str())
            {
                e.push(format!("invalid feature state: {state}"));
            }
        }
        for path in self.file_references() {
            if !relative(&path) {
                e.push(format!("path escapes deployment root: {path}"));
            }
        }
        if let Err(error) = self.order() {
            e.push(error);
        }
        if e.is_empty() {
            Ok(())
        } else {
            Err(e)
        }
    }
    fn order(&self) -> Result<Vec<String>, String> {
        let mut pending: BTreeMap<_, _> = self
            .services
            .iter()
            .map(|(n, s)| (n.clone(), s.depends_on.clone()))
            .collect();
        let mut order = Vec::new();
        while !pending.is_empty() {
            let Some(next) = pending
                .iter()
                .find(|(_, deps)| deps.iter().all(|d| order.contains(d)))
                .map(|(n, _)| n.clone())
            else {
                return Err("dependency cycle or unknown dependency".into());
            };
            pending.remove(&next);
            order.push(next);
        }
        Ok(order)
    }
    pub fn startup_order(&self) -> Result<Vec<String>, Vec<String>> {
        self.validate_topology()?;
        Ok(self.order().expect("topology checked"))
    }
    fn file_references(&self) -> BTreeSet<String> {
        let mut paths = BTreeSet::from([
            self.robot.profile.clone(),
            self.robot.instance.clone(),
            self.robot.calibration.clone(),
            self.observability.quota_profile.clone(),
        ]);
        for p in self.packages.values() {
            paths.insert(match &p.manifest {
                Some(m) => format!("{}/{m}", p.path),
                None => p.path.clone(),
            });
        }
        for s in self.services.values() {
            paths.insert(s.release.clone());
            if let Some(r) = &s.resources {
                paths.extend(
                    [&r.scheduling_profile, &r.limits_profile]
                        .into_iter()
                        .flatten()
                        .cloned(),
                );
            }
        }
        paths.extend(
            self.connections
                .iter()
                .filter_map(|c| c.timing_profile.clone()),
        );
        paths
    }
    pub fn plan(&self, root: &Path) -> Plan {
        let mut blockers = self.validate_topology().err().unwrap_or_default();
        if self.metadata.purpose == "design" {
            blockers.push("purpose=design cannot be deployed".into());
        }
        // No runtime provider has completed installation/qualification in this offline tool.
        for provider in self
            .services
            .values()
            .map(|s| &s.provider)
            .collect::<BTreeSet<_>>()
        {
            blockers.push(format!("provider not installed or verified: {provider}"));
        }
        let canonical_root = root.canonicalize().ok();
        for path in self.file_references() {
            if !relative(&path) {
                continue;
            }
            match root.join(&path).canonicalize() {
                Ok(p)
                    if p.is_file() && canonical_root.as_ref().is_some_and(|r| p.starts_with(r)) => {
                }
                _ => blockers.push(format!("missing or escaping file: {path}")),
            }
        }
        Plan {
            executable: false,
            robot_id: self.robot.id.clone(),
            startup_order: self.startup_order().unwrap_or_default(),
            blockers,
        }
    }
}
