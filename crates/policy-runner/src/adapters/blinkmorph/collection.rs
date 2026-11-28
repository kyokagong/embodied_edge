//! PC recording coordination runs outside the policy thread. No robot transport here.
use serde::{Deserialize, Serialize};
use serde_json::{json, Value};
use std::{
    io::{Read, Write},
    net::{SocketAddr, TcpStream},
    path::PathBuf,
    sync::{mpsc, Arc, Mutex},
    thread,
    time::Duration,
};
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Config {
    pub root: PathBuf,
    pub pc_recording: SocketAddr,
    pub sdk_journal_directory: PathBuf,
}
pub struct Capture {
    pub id: String,
    state: Arc<Mutex<Value>>,
    stop: Option<mpsc::Sender<Value>>,
}
fn request(addr: SocketAddr, action: Option<(&str, &str)>) -> Result<Value, String> {
    let mut s =
        TcpStream::connect_timeout(&addr, Duration::from_millis(300)).map_err(|e| e.to_string())?;
    s.set_read_timeout(Some(Duration::from_millis(300)))
        .map_err(|e| e.to_string())?;
    s.set_write_timeout(Some(Duration::from_millis(300)))
        .map_err(|e| e.to_string())?;
    let body = action.map(|(action, id)| json!({"action":action,"collection_id":id}).to_string());
    let path = if body.is_some() {
        "/v2/mocap/preview/recording"
    } else {
        "/v2/mocap/preview"
    };
    let length = body
        .as_ref()
        .map(|b| format!("Content-Length: {}\r\n", b.len()))
        .unwrap_or_default();
    write!(s,"{} {path} HTTP/1.1\r\nHost: {addr}\r\nContent-Type: application/json\r\n{length}Connection: close\r\n\r\n{}",if body.is_some(){"POST"}else{"GET"},body.as_deref().unwrap_or("")).map_err(|e|e.to_string())?;
    let mut raw = String::new();
    s.take(262145)
        .read_to_string(&mut raw)
        .map_err(|e| e.to_string())?;
    if raw.len() > 262144 {
        return Err("collection_response_too_large".into());
    }
    let (head, body) = raw
        .split_once("\r\n\r\n")
        .ok_or("collection_invalid_http")?;
    let value: Value = serde_json::from_str(body).map_err(|e| e.to_string())?;
    if !head.starts_with("HTTP/1.1 200 ") {
        return Err(format!("pc_recording_rejected:{value}"));
    }
    Ok(value)
}
impl Capture {
    pub fn start(config: Config, name: String, context: Value) -> Result<Self, String> {
        if !config.pc_recording.ip().is_loopback()
            || config.pc_recording.port() == 0
            || name.is_empty()
            || name.len() > 128
            || !config.sdk_journal_directory.is_dir()
        {
            return Err("collection_configuration_invalid".into());
        }
        std::fs::create_dir_all(&config.root).map_err(|e| e.to_string())?;
        let id = format!("teleop-{:016x}", rand::random::<u64>());
        let dir = config.root.join(&id);
        std::fs::create_dir(&dir).map_err(|e| e.to_string())?;
        let initial = json!({"schema":"embodied.teleop.collection/v1","collection_id":id,"episode_id":id,"task_name":name,"status":"preparing","context":context,"sdk_journal_directory":config.sdk_journal_directory,"training_ready":false});
        std::fs::write(dir.join("manifest.json"), initial.to_string())
            .map_err(|e| e.to_string())?;
        let state = Arc::new(Mutex::new(initial));
        let shared = state.clone();
        let identity = id.clone();
        let (tx, rx) = mpsc::channel::<Value>();
        thread::Builder::new()
            .name("teleop-recording".into())
            .spawn(move || {
                let mut final_context = Value::Null;
                let result = (|| -> Result<(), String> {
                    let ready = request(config.pc_recording, Some(("start", &identity)))?;
                    if ready["recording"]["collection_id"] != identity
                        || ready["recording"]["active"] != true
                    {
                        return Err("pc_recording_identity_missing".into());
                    }
                    {
                        let mut v = shared.lock().unwrap();
                        v["status"] = "recording".into();
                        v["pc_recording"] = ready["recording"].clone();
                    }
                    loop {
                        match rx.recv_timeout(Duration::from_secs(1)) {
                            Ok(v) => {
                                final_context = v;
                                break;
                            }
                            Err(mpsc::RecvTimeoutError::Disconnected) => break,
                            Err(mpsc::RecvTimeoutError::Timeout) => {
                                let v = request(config.pc_recording, None)?;
                                if v["recording"]["active"] != true
                                    || v["recording"]["collection_id"] != identity
                                    || !v["recording"]["last_error"].is_null()
                                {
                                    return Err("pc_recording_lost_or_incomplete".into());
                                }
                            }
                        }
                    }
                    Ok(())
                })();
                {
                    let mut v = shared.lock().unwrap();
                    v["status"] = if result.is_err() {
                        "failed"
                    } else {
                        "finalizing"
                    }
                    .into();
                    v["error"] = json!(result.as_ref().err());
                }
                // Always attempt cleanup, including lost start responses. Scoped ID prevents stopping another recorder.
                let stopped =
                    request(config.pc_recording, Some(("stop", &identity))).and_then(|v| {
                        if v["recording"]["active"] == false
                            && v["recording"]["last_error"].is_null()
                        {
                            Ok(v)
                        } else {
                            Err("pc_recording_finalization_failed".into())
                        }
                    });
                let mut v = shared.lock().unwrap();
                v["end_context"] = final_context;
                v["status"] = if result.is_ok() && stopped.is_ok() {
                    "complete"
                } else {
                    "failed"
                }
                .into();
                v["error"] = json!(result.err().or_else(|| stopped.as_ref().err().cloned()));
                if let Ok(stop) = stopped {
                    v["pc_final"] = stop["recording"].clone();
                }
                v["control_stop_verified"] = false.into(); // Control state/receipt must be checked independently.
                v["alignment_quality"] = "unknown".into();
                // SDK journal is a referenced live audit stream; never claim a sealed dataset without its checksums.
                v["dataset_complete"] = false.into();
                if let Err(e) = std::fs::write(dir.join("summary.json"), v.to_string()) {
                    v["status"] = "failed".into();
                    v["error"] = e.to_string().into();
                }
            })
            .map_err(|e| e.to_string())?;
        Ok(Self {
            id,
            state,
            stop: Some(tx),
        })
    }
    pub fn snapshot(&self) -> Value {
        self.state.lock().unwrap().clone()
    }
    pub fn is_active(&self) -> bool {
        self.stop.is_some()
    }
    pub fn stop(&mut self, context: Value) {
        if let Some(tx) = self.stop.take() {
            let _ = tx.send(context);
        }
    }
}
impl Drop for Capture {
    fn drop(&mut self) {
        self.stop(Value::Null);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::net::TcpListener;
    #[test]
    fn pc_recording_handshake_health_stop_and_summary_are_scoped() {
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let address = listener.local_addr().unwrap();
        let server = thread::spawn(move || {
            let mut id = String::new();
            for n in 0..3 {
                let (mut s, _) = listener.accept().unwrap();
                let mut raw = Vec::new();
                while !raw.ends_with(b"\r\n\r\n") {
                    let mut b = [0];
                    s.read_exact(&mut b).unwrap();
                    raw.push(b[0]);
                }
                let head = String::from_utf8(raw).unwrap();
                let mut stop = false;
                if head.starts_with("POST") {
                    let len: usize = head
                        .lines()
                        .find_map(|l| l.strip_prefix("Content-Length: "))
                        .unwrap()
                        .trim()
                        .parse()
                        .unwrap();
                    let mut b = vec![0; len];
                    s.read_exact(&mut b).unwrap();
                    let v: Value = serde_json::from_slice(&b).unwrap();
                    if n == 0 {
                        id = v["collection_id"].as_str().unwrap().to_string();
                    } else {
                        assert_eq!(v["collection_id"], id);
                        stop = true;
                    }
                } else {
                    assert!(!head.contains("Content-Length:"));
                }
                let body=json!({"recording":{"active":!stop,"collection_id":id,"last_error":null,"directory":"/pc/sample"}}).to_string();
                write!(
                    s,
                    "HTTP/1.1 200 OK\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{body}",
                    body.len()
                )
                .unwrap();
            }
        });
        let root = std::env::temp_dir().join(format!("collection-check-{}", rand::random::<u64>()));
        std::fs::create_dir(&root).unwrap();
        let mut c = Capture::start(
            Config {
                root: root.clone(),
                pc_recording: address,
                sdk_journal_directory: root.clone(),
            },
            "task".into(),
            json!({"model":"test"}),
        )
        .unwrap();
        let until = std::time::Instant::now() + Duration::from_secs(5);
        while c.snapshot()["status"] == "preparing" && std::time::Instant::now() < until {
            thread::sleep(Duration::from_millis(10));
        }
        assert_eq!(c.snapshot()["status"], "recording");
        thread::sleep(Duration::from_millis(1150)); // Exercise the GET health request.
        c.stop(json!({"published":2}));
        while !["complete", "failed"].contains(&c.snapshot()["status"].as_str().unwrap_or(""))
            && std::time::Instant::now() < until
        {
            thread::sleep(Duration::from_millis(10));
        }
        assert_eq!(c.snapshot()["status"], "complete");
        assert_eq!(c.snapshot()["dataset_complete"], false);
        assert!(root.join(&c.id).join("summary.json").exists());
        server.join().unwrap();
        std::fs::remove_dir_all(root).unwrap();
    }
}

#[cfg(test)]
mod failure_tests {
    use super::*;
    use std::net::TcpListener;
    #[test]
    fn rejected_start_never_becomes_ready_or_stops_another_owner() {
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let address = listener.local_addr().unwrap();
        let server = thread::spawn(move || {
            let mut expected = String::new();
            for n in 0..2 {
                let (mut s, _) = listener.accept().unwrap();
                let mut header = Vec::new();
                while !header.ends_with(b"\r\n\r\n") {
                    let mut b = [0];
                    s.read_exact(&mut b).unwrap();
                    header.push(b[0]);
                }
                let header = String::from_utf8(header).unwrap();
                let len: usize = header
                    .lines()
                    .find_map(|l| l.strip_prefix("Content-Length: "))
                    .unwrap()
                    .trim()
                    .parse()
                    .unwrap();
                let mut bytes = vec![0; len];
                s.read_exact(&mut bytes).unwrap();
                let value: Value = serde_json::from_slice(&bytes).unwrap();
                if n == 0 {
                    expected = value["collection_id"].as_str().unwrap().into();
                    assert_eq!(value["action"], "start");
                } else {
                    assert_eq!(value["collection_id"], expected);
                    assert_eq!(value["action"], "stop");
                }
                let body = "{\"error\":\"recording_owned_by_another_session\"}";
                write!(s,"HTTP/1.1 409 Conflict\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{body}",body.len()).unwrap();
            }
        });
        let root =
            std::env::temp_dir().join(format!("collection-failure-{}", rand::random::<u64>()));
        std::fs::create_dir(&root).unwrap();
        let capture = Capture::start(
            Config {
                root: root.clone(),
                pc_recording: address,
                sdk_journal_directory: root.clone(),
            },
            "task".into(),
            json!({}),
        )
        .unwrap();
        let until = std::time::Instant::now() + Duration::from_secs(5);
        while !root.join(&capture.id).join("summary.json").exists()
            && std::time::Instant::now() < until
        {
            thread::sleep(Duration::from_millis(10));
        }
        assert_eq!(capture.snapshot()["status"], "failed");
        assert_eq!(capture.snapshot()["dataset_complete"], false);
        server.join().unwrap();
        std::fs::remove_dir_all(root).unwrap();
    }
}
