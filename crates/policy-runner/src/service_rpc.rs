//! Private, bounded local RPC transport for the single configured policy worker.
use crate::adapters::blinkmorph::service::{Command, Config, Controller};
use edge_core::policy_rpc::{
    clock_ns, read_frame, write_frame, Request, RequestKind, Response, ServiceInfo, VERSION,
};
use serde::{Deserialize, Serialize};
use serde_json::Value;
use sha2::{Digest, Sha256};
use std::io::{Read, Write};
use std::os::linux::net::SocketAddrExt;
use std::os::unix::ffi::OsStrExt;
use std::{
    fs::{self, File, OpenOptions},
    os::{
        fd::AsRawFd,
        unix::{
            fs::{FileTypeExt, MetadataExt, OpenOptionsExt, PermissionsExt},
            net::{SocketAddr, UnixDatagram, UnixListener, UnixStream},
        },
    },
    path::{Path, PathBuf},
    sync::{
        atomic::{AtomicBool, Ordering},
        Arc,
    },
    thread,
    time::{Duration, Instant},
};
const MAX_CLIENTS: usize = 8;
const IO_TIMEOUT: Duration = Duration::from_millis(200);
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RunnerConfig {
    pub schema: String,
    pub engine: String,
    pub model_contract: String,
    pub policy: Config,
}
impl RunnerConfig {
    pub fn validate(&self) -> Result<(), String> {
        if self.schema != "embodied.policy.runner/v1" {
            return Err("unsupported_policy_runner_schema".into());
        }
        crate::backend::EngineKind::parse(&self.engine)?;
        if !["blinkmorph-v1","mimic-compact-ref-feedback/v1"].contains(&self.model_contract.as_str()) {
            return Err(format!(
                "unsupported_policy_model_contract: {}",
                self.model_contract
            ));
        }
        self.policy.validate()
    }
}
/// Config is local deployment input, bounded independently of the model package.
fn read_config_bytes(path: &Path) -> Result<Vec<u8>, String> {
    const MAX_CONFIG_BYTES: u64 = 65_536;
    let file = OpenOptions::new()
        .read(true)
        .custom_flags(libc::O_NOFOLLOW | libc::O_NONBLOCK | libc::O_CLOEXEC)
        .open(path)
        .map_err(|e| e.to_string())?;
    let metadata = file.metadata().map_err(|e| e.to_string())?;
    if !metadata.is_file()
        || metadata.uid() != unsafe { libc::geteuid() }
        || metadata.mode() & 0o022 != 0
    {
        return Err("policy_config_requires_owned_regular_nonwritable_by_others_file".into());
    }
    if metadata.len() > MAX_CONFIG_BYTES {
        return Err("policy_config_exceeds_65536_bytes".into());
    }
    let mut bytes = Vec::new();
    file.take(MAX_CONFIG_BYTES + 1)
        .read_to_end(&mut bytes)
        .map_err(|e| e.to_string())?;
    if bytes.len() as u64 > MAX_CONFIG_BYTES {
        return Err("policy_config_exceeds_65536_bytes".into());
    }
    Ok(bytes)
}
pub fn read_config(path: &Path) -> Result<RunnerConfig, String> {
    serde_json::from_slice(&read_config_bytes(path)?).map_err(|e| e.to_string())
}
/// The process remains shared; deployment configuration selects the supported ABI.
pub fn run_file(path: &Path, socket: &Path, shutdown: &AtomicBool) -> Result<(), String> {
    run_file_with_adapter(path, socket, None, shutdown)
}

pub fn run_file_with_adapter(
    path: &Path,
    socket: &Path,
    adapter: Option<&str>,
    shutdown: &AtomicBool,
) -> Result<(), String> {
    let bytes = read_config_bytes(path)?;
    let value: Value = serde_json::from_slice(&bytes).map_err(|e| e.to_string())?;
    let is_x2_passthrough = adapter == Some("x2-passthrough")
        || value["schema"] == edge_core::x2::POLICY_CONFIG_SCHEMA
        || value["model_contract"] == edge_core::x2::CONTRACT;
    if is_x2_passthrough {
        crate::adapters::x2_passthrough::run(
            serde_json::from_slice(&bytes).map_err(|e| e.to_string())?,
            socket,
            shutdown,
        )
    } else if value["schema"] == crate::config::SCHEMA_V2 {
        let cfg = crate::config::RunnerConfigV2::from_bytes(&bytes)?;
        crate::runtime::run_v2(cfg, socket, shutdown)
    } else if value["model_contract"] == edge_core::bumi::CONTRACT {
        crate::adapters::bumi::run(
            serde_json::from_slice(&bytes).map_err(|e| e.to_string())?,
            socket,
            shutdown,
        )
    } else {
        run(
            serde_json::from_slice(&bytes).map_err(|e| e.to_string())?,
            socket,
            shutdown,
        )
    }
}
/// Transport handlers receive the original local monotonic age, including IPC waiting.
pub trait Handler: Send + Sync + 'static {
    fn snapshot(&self) -> Result<Value, String>;
    fn command(
        &self,
        generation: u64,
        command: Value,
        received_at: Instant,
    ) -> Result<Value, String>;
    fn command_with_request_id(&self, generation: u64, command: Value,
        received_at: Instant, _request_id: String) -> Result<Value, String> {
        self.command(generation, command, received_at)
    }
}
impl Handler for Controller {
    fn snapshot(&self) -> Result<Value, String> {
        let snapshot=Controller::snapshot(self);
        let mut value=serde_json::to_value(&snapshot).map_err(|e|e.to_string())?;
        value["control_state"]=serde_json::to_value(snapshot.control_state()).map_err(|e|e.to_string())?;
        Ok(value)
    }
    fn command(
        &self,
        generation: u64,
        command: Value,
        received_at: Instant,
    ) -> Result<Value, String> {
        let command: Command =
            serde_json::from_value(command).map_err(|e| format!("invalid_policy_command: {e}"))?;
        serde_json::to_value(self.command_received(generation, command, received_at)?)
            .map_err(|e| e.to_string())
    }
    fn command_with_request_id(&self, generation: u64, command: Value,
        received_at: Instant, request_id: String) -> Result<Value, String> {
        let command = serde_json::from_value(command)
            .map_err(|e| format!("invalid_policy_command: {e}"))?;
        serde_json::to_value(Controller::command_with_request_id(
            self, generation, command, received_at, Some(request_id))?)
            .map_err(|e| e.to_string())
    }
}
pub struct RpcServer {
    listener: UnixListener,
    path: PathBuf,
    _owner: File,
    _singleton: UnixDatagram,
    socket_identity: (u64, u64),
}
impl RpcServer {
    pub fn bind(path: &Path) -> Result<Self, String> {
        reject_symlink_ancestors(path)?;
        let parent = path
            .parent()
            .filter(|p| !p.as_os_str().is_empty())
            .ok_or("policy_socket_requires_private_parent")?;
        if path.file_name().is_none() {
            return Err("invalid_policy_socket_path".into());
        }
        match fs::symlink_metadata(parent) {
            Ok(_) => {}
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => {
                use std::os::unix::fs::DirBuilderExt;
                fs::DirBuilder::new()
                    .recursive(true)
                    .mode(0o700)
                    .create(parent)
                    .map_err(|e| e.to_string())?;
            }
            Err(e) => return Err(e.to_string()),
        }
        let metadata = fs::symlink_metadata(parent).map_err(|e| e.to_string())?;
        if !metadata.is_dir()
            || metadata.uid() != unsafe { libc::geteuid() }
            || metadata.mode() & 0o777 != 0o700
        {
            return Err("policy_socket_parent_must_be_owned_private_directory_0700".into());
        }
        let canonical_path = parent
            .canonicalize()
            .map_err(|e| e.to_string())?
            .join(path.file_name().unwrap());
        let mut digest = Sha256::new();
        digest.update(unsafe { libc::geteuid() }.to_le_bytes());
        digest.update(canonical_path.as_os_str().as_bytes());
        let address =
            SocketAddr::from_abstract_name(format!("embodied-policy-{:x}", digest.finalize()))
                .map_err(|e| e.to_string())?;
        // A retained kernel namespace entry survives deletion/replacement of the filesystem lock.
        let singleton = UnixDatagram::bind_addr(&address)
            .map_err(|e| format!("policy_socket_already_owned: {e}"))?;
        let lock_path = path.with_file_name(format!(
            "{}.lock",
            path.file_name().unwrap().to_string_lossy()
        ));
        let owner = OpenOptions::new()
            .create(true)
            .truncate(false)
            .read(true)
            .write(true)
            .mode(0o600)
            .custom_flags(libc::O_NOFOLLOW | libc::O_CLOEXEC)
            .open(lock_path)
            .map_err(|e| e.to_string())?;
        let metadata = owner.metadata().map_err(|e| e.to_string())?;
        if !metadata.is_file()
            || metadata.nlink() != 1
            || metadata.uid() != unsafe { libc::geteuid() }
            || metadata.mode() & 0o777 != 0o600
        {
            return Err("invalid_policy_socket_owner_lock".into());
        }
        if unsafe { libc::flock(owner.as_raw_fd(), libc::LOCK_EX | libc::LOCK_NB) } != 0 {
            return Err("policy_socket_already_owned".into());
        }
        match fs::symlink_metadata(path) {
            Ok(metadata)
                if metadata.file_type().is_socket()
                    && metadata.uid() == unsafe { libc::geteuid() } =>
            {
                if socket_is_live(path)? {
                    return Err("policy_socket_has_live_listener".into());
                }
                let current = fs::symlink_metadata(path).map_err(|e| e.to_string())?;
                if (current.dev(), current.ino()) != (metadata.dev(), metadata.ino()) {
                    return Err("policy_socket_changed_during_bind".into());
                }
                fs::remove_file(path).map_err(|e| e.to_string())?;
            }
            Ok(_) => return Err("refusing_to_replace_non_owned_policy_socket".into()),
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => {}
            Err(e) => return Err(e.to_string()),
        }
        let listener = UnixListener::bind(path).map_err(|e| e.to_string())?;
        fs::set_permissions(path, fs::Permissions::from_mode(0o600)).map_err(|e| e.to_string())?;
        listener.set_nonblocking(true).map_err(|e| e.to_string())?;
        let metadata = fs::symlink_metadata(path).map_err(|e| e.to_string())?;
        Ok(Self {
            listener,
            path: path.into(),
            _owner: owner,
            _singleton: singleton,
            socket_identity: (metadata.dev(), metadata.ino()),
        })
    }
    /// One frame per connection. The bounded workers are drained before the handler is dropped.
    pub fn serve(
        self,
        handler: Arc<dyn Handler>,
        info: ServiceInfo,
        shutdown: &AtomicBool,
    ) -> Result<(), String> {
        let mut clients: Vec<thread::JoinHandle<()>> = Vec::new();
        let result = loop {
            clients.retain_mut(|client| !client.is_finished());
            if shutdown.load(Ordering::Acquire) {
                break Ok(());
            }
            match self.listener.accept() {
                Ok((stream, _)) => {
                    let accepted_at = Instant::now();
                    if clients.len() >= MAX_CLIENTS || verify_peer(&stream).is_err() {
                        continue;
                    }
                    let handler = handler.clone();
                    let info = info.clone();
                    match thread::Builder::new()
                        .name("policy-rpc".into())
                        .spawn(move || {
                            let _ = serve_connection(stream, handler.as_ref(), &info, accepted_at);
                        }) {
                        Ok(client) => clients.push(client),
                        Err(e) => break Err(e.to_string()),
                    }
                }
                Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => {
                    thread::sleep(Duration::from_millis(2))
                }
                Err(e) if e.kind() == std::io::ErrorKind::Interrupted => {}
                Err(e) => break Err(e.to_string()),
            }
        };
        for client in clients {
            let _ = client.join();
        }
        result
    }
}
impl Drop for RpcServer {
    fn drop(&mut self) {
        if fs::symlink_metadata(&self.path)
            .is_ok_and(|m| (m.dev(), m.ino()) == self.socket_identity)
        {
            let _ = fs::remove_file(&self.path);
        }
    }
}
fn reject_symlink_ancestors(path: &Path) -> Result<(), String> {
    let absolute = if path.is_absolute() {
        path.to_path_buf()
    } else {
        std::env::current_dir()
            .map_err(|e| e.to_string())?
            .join(path)
    };
    let mut prefix = PathBuf::new();
    for part in absolute.components() {
        if matches!(part, std::path::Component::ParentDir) {
            return Err("policy_socket_parent_traversal_rejected".into());
        }
        prefix.push(part);
        match fs::symlink_metadata(&prefix) {
            Ok(metadata) if metadata.file_type().is_symlink() => {
                return Err("policy_socket_symlink_ancestor_rejected".into())
            }
            Ok(_) => {}
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => {}
            Err(e) => return Err(e.to_string()),
        }
    }
    Ok(())
}
fn socket_is_live(path: &Path) -> Result<bool, String> {
    use std::os::fd::FromRawFd;
    let bytes = path.as_os_str().as_bytes();
    let mut address: libc::sockaddr_un = unsafe { std::mem::zeroed() };
    if bytes.len() >= address.sun_path.len() {
        return Err("policy_socket_path_too_long".into());
    }
    address.sun_family = libc::AF_UNIX as libc::sa_family_t;
    for (dest, src) in address.sun_path.iter_mut().zip(bytes) {
        *dest = *src as libc::c_char;
    }
    let raw = unsafe {
        libc::socket(
            libc::AF_UNIX,
            libc::SOCK_STREAM | libc::SOCK_NONBLOCK | libc::SOCK_CLOEXEC,
            0,
        )
    };
    if raw < 0 {
        return Err(std::io::Error::last_os_error().to_string());
    }
    let _socket = unsafe { UnixStream::from_raw_fd(raw) };
    let size =
        (std::mem::offset_of!(libc::sockaddr_un, sun_path) + bytes.len() + 1) as libc::socklen_t;
    if unsafe { libc::connect(raw, &address as *const _ as *const libc::sockaddr, size) } == 0 {
        return Ok(true);
    }
    match std::io::Error::last_os_error().raw_os_error() {
        Some(libc::ECONNREFUSED) => Ok(false),
        Some(libc::EINPROGRESS | libc::EAGAIN | libc::EALREADY) => Ok(true),
        _ => Err("cannot_establish_existing_policy_socket_is_stale".into()),
    }
}
struct DeadlineStream {
    stream: UnixStream,
    deadline: Instant,
}
impl DeadlineStream {
    fn remaining(&self) -> std::io::Result<Duration> {
        self.deadline
            .checked_duration_since(Instant::now())
            .filter(|d| !d.is_zero())
            .ok_or_else(|| {
                std::io::Error::new(std::io::ErrorKind::TimedOut, "policy_frame_deadline")
            })
    }
}
impl Read for DeadlineStream {
    fn read(&mut self, bytes: &mut [u8]) -> std::io::Result<usize> {
        self.stream.set_read_timeout(Some(self.remaining()?))?;
        self.stream.read(bytes)
    }
}
impl Write for DeadlineStream {
    fn write(&mut self, bytes: &[u8]) -> std::io::Result<usize> {
        self.stream.set_write_timeout(Some(self.remaining()?))?;
        self.stream.write(bytes)
    }
    fn flush(&mut self) -> std::io::Result<()> {
        self.stream.flush()
    }
}
fn verify_peer(stream: &UnixStream) -> Result<(), String> {
    let mut cred = libc::ucred {
        pid: 0,
        uid: 0,
        gid: 0,
    };
    let mut size = std::mem::size_of::<libc::ucred>() as libc::socklen_t;
    let result = unsafe {
        libc::getsockopt(
            stream.as_raw_fd(),
            libc::SOL_SOCKET,
            libc::SO_PEERCRED,
            &mut cred as *mut _ as *mut libc::c_void,
            &mut size,
        )
    };
    if result != 0
        || size as usize != std::mem::size_of::<libc::ucred>()
        || cred.uid != unsafe { libc::geteuid() }
    {
        return Err("policy_peer_uid_mismatch".into());
    }
    Ok(())
}
fn serve_connection(
    stream: UnixStream,
    handler: &dyn Handler,
    info: &ServiceInfo,
    accepted_at: Instant,
) -> Result<(), String> {
    let mut stream = DeadlineStream {
        stream,
        deadline: accepted_at + IO_TIMEOUT,
    };
    let request: Request = read_frame(&mut stream)?;
    let request_id = request.request_id.clone();
    let result = (|| {
        let anchor = Instant::now();
        let now = clock_ns()?;
        request.validate(now)?;
        if request
            .expected_service_instance
            .as_ref()
            .is_some_and(|expected| expected != &info.instance_id)
        {
            return Err("policy_service_instance_mismatch".into());
        }
        match request.kind {
            RequestKind::Snapshot => handler.snapshot(),
            RequestKind::Command {
                generation,
                received_at_ns,
                command,
            } => {
                let received_at = anchor
                    .checked_sub(Duration::from_nanos(now - received_at_ns))
                    .ok_or("invalid_policy_command_source_instant")?;
                handler.command_with_request_id(generation, command, received_at, request_id.clone())
            }
        }
    })();
    let (snapshot, error) = match result {
        Ok(s) => (Some(s), None),
        Err(e) => (None, Some(e.chars().take(2048).collect())),
    };
    let response = Response {
        version: VERSION,
        request_id,
        service: info.clone(),
        snapshot,
        error,
    };
    // The bounded serializer refuses oversized snapshots before writing any frame.
    write_frame(&mut stream, &response)
}
/// Loading and warmup are complete before the service is allowed to report model readiness.
pub fn run(mut config: RunnerConfig, socket: &Path, shutdown: &AtomicBool) -> Result<(), String> {
    config.validate()?;
    if config.policy.backend_engine.is_none() {
        config.policy.backend_engine = Some(config.engine.clone());
    }
    let server = RpcServer::bind(socket)?;
    let controller = Controller::spawn(config.policy)?;
    let model_id = controller.snapshot().model_id;
    if model_id.starts_with("q1-mimic-") != (config.model_contract=="mimic-compact-ref-feedback/v1"){
        return Err("configured_model_contract_does_not_match_loaded_package".into());
    }
    let info = ServiceInfo {
        instance_id: format!(
            "{}-{}-{:016x}",
            std::process::id(),
            clock_ns()?,
            rand::random::<u64>()
        ),
        pid: std::process::id(),
        engine: config.engine,
        model_contract: config.model_contract,
        model_loaded: true,
        warmup_completed: true,
        model_id: Some(model_id),
    };
    // Dropping the sole Controller invokes its existing stop/join lifecycle without fabricating a receipt.
    server.serve(Arc::new(controller), info, shutdown)
}
