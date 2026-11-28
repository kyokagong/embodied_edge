use serde::Deserialize;
use std::collections::BTreeMap;

macro_rules! schema {
    ($name:ident { $($field:ident : $ty:ty),* $(,)? }) => {
        #[derive(Clone, Debug, Deserialize)]
        #[serde(rename_all = "camelCase", deny_unknown_fields)]
        pub struct $name { $(pub $field: $ty),* }
    };
}
schema!(Deployment {
    api_version: String, kind: String, metadata: Metadata, hosts: BTreeMap<String, Host>,
    robot: Robot, packages: BTreeMap<String, Package>, services: BTreeMap<String, Service>,
    connections: Vec<Connection>, features: BTreeMap<String, String>, tunnels: BTreeMap<String, Tunnel>,
    credentials: BTreeMap<String, Credential>, lifecycle: Lifecycle, observability: Observability
});
schema!(Metadata {
    name: String,
    purpose: String
});
schema!(Host {
    architecture: String,
    supervisor: String
});
schema!(Robot {
    id: String,
    profile: String,
    instance: String,
    calibration: String,
    control_placement: String,
    motion_resource: String,
    auto_arm: bool
});
schema!(Package { path: String, manifest: Option<String>, adapter: Option<String> });
schema!(Service { role: String, host: String, provider: String, release: String, required: bool,
    depends_on: Vec<String>, provides: Option<BTreeMap<String, Endpoint>>, resources: Option<Resources>,
    restart: Option<Restart>, package: Option<String>, scene_package: Option<String>,
    input_package: Option<String>, reconnect: Option<String> });
schema!(Endpoint { transport: String, address: String, protocol: String, codecs: Vec<String>,
    authentication: Option<String>, tunnel: Option<String> });
schema!(Resources { scheduling_profile: Option<String>, inference_threads: Option<u32>,
    limits_profile: Option<String>, max_frame_bytes: Option<u32>, max_queued_frames: Option<u32>, overflow: Option<String> });
schema!(Restart {
    mode: String,
    max_attempts: u32,
    initial_state: String
});
schema!(Connection { id: String, from: String, to: String, protocol: String, codec: String,
    delivery: String, requires: Option<Vec<String>>, timing_profile: Option<String>, optional: Option<bool> });
schema!(Tunnel {
    client_host: String,
    server_host: String,
    local_bind: String,
    remote_bind: String,
    credential_ref: String,
    reconnect_starts_new_stream: bool
});
schema!(Credential { source: String, path: Option<String> });
schema!(Lifecycle {
    startup: String,
    shutdown: String,
    health_check: String,
    readiness: String,
    update: String,
    rollback: String,
    automatic_motion_resume: bool
});
schema!(Observability { directory: String, queue_policy: String, include: Vec<String>, quota_profile: String });
