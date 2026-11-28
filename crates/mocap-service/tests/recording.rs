use mocap_service::record::{inspect, Record, Recorder};
use std::path::PathBuf;
fn dir(name: &str) -> PathBuf {
    std::env::temp_dir().join(format!("mocap-{name}-{}", std::process::id()))
}
#[test]
fn recording_is_streamed_bounded_and_inspection_detects_truncated_tail() {
    let path = dir("record");
    let _ = std::fs::remove_dir_all(&path);
    let mut r = Recorder::create(&path, 2048, 1024).unwrap();
    r.push(Record::event("connected", 1)).unwrap();
    r.finish().unwrap();
    let result = inspect(&path, 4096).unwrap();
    assert_eq!(result.records, 1);
    assert!(!result.incomplete_tail);
    assert!(path.join("SHA256SUMS").exists());
    use std::io::Write;
    let mut f = std::fs::OpenOptions::new()
        .append(true)
        .open(path.join("raw-000.jsonl"))
        .unwrap();
    f.write_all(b"{broken").unwrap();
    assert!(inspect(&path, 4096).unwrap().incomplete_tail);
    std::fs::remove_dir_all(path).unwrap();
}
#[test]
fn inspection_rejects_an_accepted_record_without_packet_and_frame_evidence() {
    let path = dir("invalid-evidence");
    let _ = std::fs::remove_dir_all(&path);
    let mut recorder = Recorder::create(&path, 2048, 1024).unwrap();
    let mut r = Record::event("claimed_packet", 1);
    r.accepted = true;
    recorder.push(r).unwrap();
    recorder.finish().unwrap();
    assert!(inspect(&path, 4096).is_err());
    std::fs::remove_dir_all(path).unwrap();
}
