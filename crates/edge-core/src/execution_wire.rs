//! Independent authenticated execution v3 transport. TCP is only framing/reliability;
//! every bounded frame is HMAC authenticated and bound to a fresh connection challenge.
//! Time values in requests/targets are runtime monotonic nanoseconds. The sender's
//! envelope timestamp and echoed four-timestamp exchange prevent stale connections.
use crate::execution::{Binding, Receipt, SourceKind, Target};
use hmac::{Hmac, Mac};
use serde::{Deserialize, Serialize};
use sha2::Sha256;
use std::{
    io::{Read, Write},
    net::{TcpStream, ToSocketAddrs},
    sync::OnceLock,
    time::{Duration, Instant},
};

pub const WIRE_VERSION: u32 = 3;
pub const MAX_FRAME: usize = 16 * 1024;
pub const CLOCK_MAX_AGE_NS: u64 = 250_000_000;
pub const MAX_REQUEST_LEASE_NS: u64 = 200_000_000;
pub fn monotonic_ns() -> u64 {
    static START: OnceLock<Instant> = OnceLock::new();
    START
        .get_or_init(Instant::now)
        .elapsed()
        .as_nanos()
        .min(u64::MAX as u128 - 1) as u64
        + 1
}
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct WorldOdometry {
    pub valid: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub estimator_status: Option<u8>,
    pub position: [f32; 3],
    /// Pelvis/base orientation from legged odometry in wxyz order.
    pub quaternion: [f32; 4],
    pub frame_id: String,
    pub child_frame_id: String,
    pub source_stamp_ns: String,
    #[serde(default)]
    pub received_at_ns: u64,
    #[serde(default)]
    pub age_ns: u64,
}
impl WorldOdometry {
    pub fn validate(&self) -> Result<(), String> {
        if !self.valid {
            return Ok(());
        }
        let norm: f32 = self.quaternion.iter().map(|x| x * x).sum();
        if self.frame_id.is_empty()
            || self.child_frame_id.is_empty()
            || !self
                .position
                .iter()
                .chain(self.quaternion.iter())
                .all(|v| v.is_finite())
            || (norm - 1.).abs() > 0.01
        {
            return Err("invalid_runtime_world_odometry".into());
        }
        Ok(())
    }
}
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Observation {
    pub runtime_session: String,
    pub sequence: u64,
    pub observed_at_ns: u64,
    pub source: SourceKind,
    pub valid: bool,
    pub q: [f32; 22],
    pub qd: [f32; 22],
    pub gyro: [f32; 3],
    /// Pelvis IMU in project world, wxyz; installation transform is runtime-local.
    pub pelvis_quaternion: [f32; 4],
    /// Pelvis-frame IMU linear acceleration (m/s^2), forwarded from SDK for policy-side guards.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub linear_acceleration: Option<[f32; 3]>,
    /// Measured motor effort (Nm) in native 22-joint order, forwarded from SDK for policy-side guards.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub motor_effort: Option<[f32; 22]>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub world_odometry: Option<WorldOdometry>,
}
impl Observation {
    pub fn validate(&self) -> Result<(), String> {
        let norm: f32 = self.pelvis_quaternion.iter().map(|x| x * x).sum();
        if self.sequence == 0
            || self.runtime_session.is_empty()
            || !self.valid
            || !self
                .q
                .iter()
                .chain(self.qd.iter())
                .chain(self.gyro.iter())
                .chain(self.pelvis_quaternion.iter())
                .all(|v| v.is_finite())
            || self
                .linear_acceleration
                .is_some_and(|a| !a.iter().all(|v| v.is_finite()))
            || self
                .motor_effort
                .is_some_and(|e| !e.iter().all(|v| v.is_finite()))
            || (norm - 1.).abs() > 0.01
        {
            return Err("invalid_runtime_observation".into());
        }
        if let Some(odom) = &self.world_odometry {
            odom.validate()?;
        }
        Ok(())
    }
}
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct HumanInput {
    pub sample_sequence: u64,
    /// Conservative oldest input sample, already mapped into runtime time.
    pub oldest_sample_at_ns: u64,
    pub all_five_valid: bool,
    pub deadman_pressed: bool,
}
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum Request {
    Observe,
    /// Update only an enrolled native PC stream; this never prepares a task.
    RefreshHumanSource { source: crate::execution::SourceBinding },
    Prepare {
        binding: Binding,
    },
    /// Allocate the next execution epoch atomically in the runtime.
    PrepareNext { binding: Binding },
    /// Replace the reference task within the same owner/episode, without a stop.
    Transition { binding: Binding, next_binding: Binding },
    Permit {
        binding: Binding,
        operator_expires_ns: u64,
        human: Option<HumanInput>,
    },
    Target {
        target: Target,
    },
    /// Combined single-round-trip cycle request: atomically updates the permit
    /// for the observation used to compute `target`, submits and publishes `target`,
    /// and returns the receipt alongside the freshest observation for the next cycle.
    PermitAndTarget {
        operator_expires_ns: u64,
        human: Option<HumanInput>,
        target: Target,
    },
    Fence {
        binding: Binding,
    },
}
fn is_false(value: &bool) -> bool { !*value }
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Response {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub prepared_binding: Option<Binding>,
    #[serde(default, skip_serializing_if = "is_false")]
    pub read_only: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub diagnostics: Option<serde_json::Value>,
    pub runtime_session: String,
    pub runtime_received_ns: u64,
    pub state: String,
    pub observation: Option<Observation>,
    pub receipt: Option<Receipt>,
    pub stopped: bool,
    #[serde(default, skip_serializing_if="Option::is_none")]
    pub stop_confirmation_basis: Option<crate::execution::StopConfirmationBasis>,
    pub error: Option<String>,
}
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(
    tag = "kind",
    content = "payload",
    rename_all = "snake_case",
    deny_unknown_fields
)]
pub enum Message {
    Challenge {
        runtime_session: String,
    },
    Hello,
    Welcome {
        runtime_session: String,
        runtime_challenge_ns: u64,
        client_received_ns: u64,
        client_sent_ns: u64,
        runtime_received_ns: u64,
    },
    Request(Request),
    Response(Response),
}
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ClockEcho {
    pub runtime_sent_ns: u64,
    pub client_received_ns: u64,
}
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Envelope {
    pub version: u32,
    pub connection: String,
    pub principal: String,
    pub sequence: u64,
    pub sent_at_ns: u64,
    pub expires_at_ns: u64,
    pub echo: Option<ClockEcho>,
    pub body: Message,
}
pub fn seal(frame: &Envelope, key: &[u8]) -> Result<Vec<u8>, String> {
    if key.len() < 32 {
        return Err("execution_key_too_short".into());
    }
    let mut data = serde_json::to_vec(frame).map_err(|e| e.to_string())?;
    if data.len() + 32 > MAX_FRAME {
        return Err("execution_frame_too_large".into());
    }
    let mut mac = Hmac::<Sha256>::new_from_slice(key).map_err(|e| e.to_string())?;
    mac.update(&data);
    data.extend_from_slice(&mac.finalize().into_bytes());
    Ok(data)
}
pub fn open(bytes: &[u8], key: &[u8]) -> Result<Envelope, String> {
    if key.len() < 32 || bytes.len() < 32 || bytes.len() > MAX_FRAME {
        return Err("execution_frame_size_or_key".into());
    }
    let (data, tag) = bytes.split_at(bytes.len() - 32);
    let mut mac = Hmac::<Sha256>::new_from_slice(key).map_err(|e| e.to_string())?;
    mac.update(data);
    mac.verify_slice(tag)
        .map_err(|_| "execution_authentication_failed".to_string())?;
    let f: Envelope = serde_json::from_slice(data).map_err(|e| e.to_string())?;
    if f.version != WIRE_VERSION
        || f.connection.is_empty()
        || f.connection.len() > 128
        || f.principal.is_empty()
        || f.principal.len() > 256
        || f.principal.chars().any(char::is_control)
        || f.sequence == 0
    {
        return Err("execution_version_or_identity".into());
    }
    Ok(f)
}
pub fn write_frame(stream: &mut impl Write, frame: &Envelope, key: &[u8]) -> Result<(), String> {
    let data = seal(frame, key)?;
    // Keep the tiny prefix with its body: intermediary TCP forwarders may use
    // Nagle and delayed ACK even when our own sockets enable TCP_NODELAY.
    let mut framed = Vec::with_capacity(4 + data.len());
    framed.extend_from_slice(&(data.len() as u32).to_be_bytes());
    framed.extend_from_slice(&data);
    stream
        .write_all(&framed)
        .map_err(|e| e.to_string())
}
pub fn read_frame(stream: &mut impl Read, key: &[u8]) -> Result<Envelope, String> {
    let mut n = [0; 4];
    stream.read_exact(&mut n).map_err(|e| e.to_string())?;
    let len = u32::from_be_bytes(n) as usize;
    if !(32..=MAX_FRAME).contains(&len) {
        return Err("execution_frame_size".into());
    }
    let mut bytes = vec![0; len];
    stream.read_exact(&mut bytes).map_err(|e| e.to_string())?;
    open(&bytes, key)
}
#[derive(Default)]
pub struct ReplayGuard {
    highest: u64,
}
impl ReplayGuard {
    pub fn accept(&mut self, sequence: u64) -> Result<(), String> {
        if sequence == 0 || sequence <= self.highest {
            return Err("execution_replay_or_reorder".into());
        }
        self.highest = sequence;
        Ok(())
    }
}
/// Conservative offset interval runtime - client, including bounded drift (5000ppm).
#[derive(Clone, Debug)]
pub struct ClockMapping {
    lower: i128,
    upper: i128,
    updated_runtime_ns: u64,
}
impl ClockMapping {
    pub fn from_exchange(r0: u64, c1: u64, c2: u64, r3: u64, now: u64) -> Result<Self, String> {
        if c1 > c2 || r0 > r3 || r3 > now {
            return Err("clock_exchange_order".into());
        }
        Self::new(r0 as i128 - c1 as i128, r3 as i128 - c2 as i128, now)
    }
    pub fn from_client_exchange(c0: u64, r1: u64, r2: u64, c3: u64) -> Result<Self, String> {
        if c0 > c3 || r1 > r2 {
            return Err("clock_exchange_order".into());
        }
        Self::new(r2 as i128 - c3 as i128, r1 as i128 - c0 as i128, r2)
    }
    fn new(lower: i128, upper: i128, now: u64) -> Result<Self, String> {
        if lower > upper || upper - lower > MAX_REQUEST_LEASE_NS as i128 {
            return Err("clock_uncertainty_excessive".into());
        }
        Ok(Self {
            lower,
            upper,
            updated_runtime_ns: now,
        })
    }
    /// Intersect independently observed bounds; a clock step cannot silently
    /// establish a different epoch on an already authenticated connection.
    pub fn refine(&mut self, sample: Self, now: u64) -> Result<(), String> {
        let (old_lo,old_hi)=self.bounds(now)?;
        let (new_lo,new_hi)=sample.bounds(now)?;
        let lo=old_lo.max(new_lo);let hi=old_hi.min(new_hi);
        if lo>hi{return Err("clock_mapping_discontinuity".into());}
        *self=Self::new(lo,hi,now)?;Ok(())
    }
    pub fn offset_bounds(&self) -> (i128, i128) {
        (self.lower, self.upper)
    }
    pub fn bounds(&self, now: u64) -> Result<(i128,i128),String> {
        let elapsed=now.checked_sub(self.updated_runtime_ns).ok_or("clock_regression")?;
        let drift=(elapsed as i128+199)/200;
        Ok((self.lower-drift,self.upper+drift))
    }
    pub fn map_oldest(&self, client_ns: u64, now: u64) -> Result<u64, String> {
        let (lo, _) = self.bounds(now)?;
        u64::try_from(client_ns as i128 + lo).map_err(|_| "clock_mapping_overflow".into())
    }
    /// Lower bound is used for deadlines too: uncertainty can only shorten a lease.
    pub fn map_deadline(&self, client_ns: u64, now: u64) -> Result<u64, String> {
        self.map_oldest(client_ns, now)
    }
}
pub struct V3Client {
    stream: TcpStream,
    key: Vec<u8>,
    principal: String,
    connection: String,
    pub runtime_session: String,
    sequence: u64,
    incoming: ReplayGuard,
    mapping: ClockMapping,
    local_sync_ns: u64,
    runtime_sync_ns: u64,
    echo: ClockEcho,
    poisoned: bool,
}
impl V3Client {
    pub fn connect(addr: impl ToSocketAddrs, key: &[u8], principal: &str) -> Result<Self, String> {
        if key.len() < 32 {
            return Err("execution_key_too_short".into());
        }
        let addr = addr
            .to_socket_addrs()
            .map_err(|e| e.to_string())?
            .next()
            .ok_or("execution_address_missing")?;
        let mut stream =
            TcpStream::connect_timeout(&addr, Duration::from_secs(2)).map_err(|e| e.to_string())?;
        stream.set_nodelay(true).map_err(|e| e.to_string())?;
        stream
            .set_read_timeout(Some(Duration::from_millis(200)))
            .map_err(|e| e.to_string())?;
        stream
            .set_write_timeout(Some(Duration::from_millis(200)))
            .map_err(|e| e.to_string())?;
        let challenge = read_frame(&mut stream, key)?;
        let c1 = monotonic_ns();
        let Message::Challenge { runtime_session } = challenge.body else {
            return Err("execution_challenge_required".into());
        };
        if challenge.principal != "runtime" || challenge.sequence != 1 {
            return Err("execution_server_identity".into());
        }
        let c2 = monotonic_ns();
        write_frame(
            &mut stream,
            &Envelope {
                version: WIRE_VERSION,
                connection: challenge.connection.clone(),
                principal: principal.into(),
                sequence: 1,
                sent_at_ns: c2,
                expires_at_ns: challenge.expires_at_ns,
                echo: Some(ClockEcho {
                    runtime_sent_ns: challenge.sent_at_ns,
                    client_received_ns: c1,
                }),
                body: Message::Hello,
            },
            key,
        )?;
        let welcome = read_frame(&mut stream, key)?;
        let c3 = monotonic_ns();
        if welcome.connection != challenge.connection
            || welcome.principal != "runtime"
            || welcome.sequence != 2
        {
            return Err("execution_welcome_identity".into());
        }
        let Message::Welcome {
            runtime_session: ref rs,
            runtime_challenge_ns,
            client_received_ns,
            client_sent_ns,
            runtime_received_ns,
        } = welcome.body
        else {
            return Err("execution_welcome_required".into());
        };
        if rs != &runtime_session
            || runtime_challenge_ns != challenge.sent_at_ns
            || client_received_ns != c1
            || client_sent_ns != c2
        {
            return Err("execution_handshake_echo".into());
        }
        let mapping =
            ClockMapping::from_client_exchange(c2, runtime_received_ns, welcome.sent_at_ns, c3)?;
        let mut incoming = ReplayGuard::default();
        incoming.accept(2)?;
        Ok(Self {
            stream,
            key: key.to_vec(),
            principal: principal.into(),
            connection: challenge.connection,
            runtime_session,
            sequence: 1,
            incoming,
            mapping,
            local_sync_ns: c3,
            runtime_sync_ns: welcome.sent_at_ns,
            echo: ClockEcho {
                runtime_sent_ns: welcome.sent_at_ns,
                client_received_ns: c3,
            },
            poisoned: false,
        })
    }
    pub fn runtime_now_bounds(&self) -> Result<(u64, u64), String> {
        let now = monotonic_ns();
        let elapsed = now
            .checked_sub(self.local_sync_ns)
            .ok_or("client_clock_regression")?;
        let runtime_estimate = self
            .runtime_sync_ns
            .checked_add(elapsed)
            .ok_or("clock_mapping_overflow")?;
        let (lo,hi)=self.mapping.bounds(runtime_estimate)?;
        let convert = |offset: i128| {
            u64::try_from(now as i128 + offset).map_err(|_| "clock_mapping_overflow".to_string())
        };
        Ok((convert(lo)?, convert(hi)?))
    }
    /// Synchronous bounded request. A lost/invalid response retires this connection;
    /// callers must reconnect and prepare a fresh epoch rather than retry a target.
    pub fn request(&mut self, request: Request) -> Result<Response, String> {
        if self.poisoned {
            return Err("execution_connection_retired".into());
        }
        let result = self.request_inner(request);
        if result.is_err() {
            self.poisoned = true;
        }
        result
    }
    fn request_inner(&mut self, request: Request) -> Result<Response, String> {
        self.stream.set_read_timeout(None)
            .map_err(|e| e.to_string())?;
        let (now, _) = self.runtime_now_bounds()?;
        // Diagnostics can use the already permitted 200ms wire lease. Cap it
        // against the last runtime challenge as the two peers' conservative
        // clock lower bounds need not agree. Control mutations keep 100ms.
        let expires_at_ns = if matches!(&request, Request::Observe) {
            now.saturating_add(MAX_REQUEST_LEASE_NS)
                .min(self.echo.runtime_sent_ns.saturating_add(MAX_REQUEST_LEASE_NS))
        } else {
            now.saturating_add(MAX_REQUEST_LEASE_NS / 2)
        };
        self.sequence = self
            .sequence
            .checked_add(1)
            .ok_or("execution_sequence_overflow")?;
        let c0 = monotonic_ns();
        write_frame(
            &mut self.stream,
            &Envelope {
                version: WIRE_VERSION,
                connection: self.connection.clone(),
                principal: self.principal.clone(),
                sequence: self.sequence,
                sent_at_ns: c0,
                expires_at_ns,
                echo: Some(self.echo.clone()),
                body: Message::Request(request),
            },
            &self.key,
        )?;
        let response = read_frame(&mut self.stream, &self.key)?;
        let c3 = monotonic_ns();
        if response.connection != self.connection
            || response.principal != "runtime"
            || response.sequence != self.sequence + 1
        {
            return Err("execution_response_identity".into());
        }
        self.incoming.accept(response.sequence)?;
        let Message::Response(result) = response.body else {
            return Err("execution_response_required".into());
        };
        if result.runtime_session != self.runtime_session {
            return Err("runtime_session_changed".into());
        }
        let mapping = ClockMapping::from_client_exchange(
            c0,
            result.runtime_received_ns,
            response.sent_at_ns,
            c3,
        )?;
        self.mapping.refine(mapping,response.sent_at_ns)?;
        self.local_sync_ns = c3;
        self.runtime_sync_ns = response.sent_at_ns;
        self.echo = ClockEcho {
            runtime_sent_ns: response.sent_at_ns,
            client_received_ns: c3,
        };
        Ok(result)
    }
}
