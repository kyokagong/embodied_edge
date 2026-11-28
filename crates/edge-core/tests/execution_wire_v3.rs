#![cfg(feature = "execution-v3")]
use edge_core::execution_wire::*;
#[test]
fn observe_survives_delayed_handshake_without_extending_mutation_lease() {
    use std::{net::TcpListener, thread, time::Duration};
    fn exchange(request: Request, delay_ms: u64) -> u64 {
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let address = listener.local_addr().unwrap();
        let worker = thread::spawn(move || {
            let (mut stream, _) = listener.accept().unwrap();
            stream.set_nodelay(true).unwrap();
            let r0 = monotonic_ns();
            let frame = |sequence, sent_at_ns, body| Envelope {
                version: WIRE_VERSION, connection: "delayed-handshake".into(),
                principal: "runtime".into(), sequence, sent_at_ns,
                expires_at_ns: sent_at_ns + MAX_REQUEST_LEASE_NS, echo: None, body,
            };
            write_frame(&mut stream, &frame(1, r0, Message::Challenge { runtime_session: "readonly-boot".into() }), &[17;32]).unwrap();
            let hello = read_frame(&mut stream, &[17;32]).unwrap();
            let r1 = monotonic_ns();
            let r2 = monotonic_ns();
            let echo = hello.echo.unwrap();
            // A transport delay after stamping the response widens the client's
            // conservative lower bound without changing either machine's clock.
            thread::sleep(Duration::from_millis(delay_ms));
            write_frame(&mut stream, &frame(2, r2, Message::Welcome {
                runtime_session: "readonly-boot".into(), runtime_challenge_ns:r0,
                client_received_ns:echo.client_received_ns, client_sent_ns:hello.sent_at_ns,
                runtime_received_ns:r1,
            }), &[17;32]).unwrap();
            let request = read_frame(&mut stream, &[17;32]).unwrap();
            let received = monotonic_ns();
            let remaining = request.expires_at_ns.saturating_sub(received);
            assert!(request.expires_at_ns <= r2 + MAX_REQUEST_LEASE_NS, "Observe cannot exceed the last authenticated challenge's existing maximum lease");
            write_frame(&mut stream, &frame(request.sequence+1, monotonic_ns(), Message::Response(Response {
                read_only:true, diagnostics:None, runtime_session:"readonly-boot".into(),
                runtime_received_ns:received, state:"read_only".into(), observation:None,
                receipt:None, stopped:false,stop_confirmation_basis:None, error:None,
            })), &[17;32]).unwrap();
            remaining
        });
        let mut client = V3Client::connect(address, &[17;32], "policy").unwrap();
        client.request(request).unwrap();
        worker.join().unwrap()
    }
    assert!(exchange(Request::Observe, 120) > 0, "an authenticated diagnostic query must retain time after a delayed handshake");
    let remaining = exchange(Request::Fence { binding: edge_core::execution::Binding {
        robot_id:"q1".into(), hardware_profile:"hardware".into(), model_package:"model".into(),
        runtime_session:"readonly-boot".into(), control_epoch:1, task_id:"task".into(),
        task_generation:1, model_generation:1, mode:edge_core::execution::Mode::Motion, source:None,
    }}, 0);
    assert!(remaining <= MAX_REQUEST_LEASE_NS / 2, "control mutation lease remains at most 100ms");
}
#[test]
fn complete_frame_is_coalesced_for_tcp_forwarders_and_preserves_framing() {
    #[derive(Default)]
    struct Capture { bytes: Vec<u8>, writes: usize }
    impl std::io::Write for Capture {
        fn write(&mut self, data: &[u8]) -> std::io::Result<usize> {
            self.writes += 1;
            self.bytes.extend_from_slice(data);
            Ok(data.len())
        }
        fn flush(&mut self) -> std::io::Result<()> { Ok(()) }
    }
    let frame = Envelope {
        version: WIRE_VERSION, connection: "forwarded".into(), principal: "policy".into(),
        sequence: 1, sent_at_ns: 100, expires_at_ns: 150, echo: None,
        body: Message::Request(Request::Observe),
    };
    let mut output = Capture::default();
    write_frame(&mut output, &frame, &[17; 32]).unwrap();
    assert_eq!(output.writes, 1, "a separate tiny prefix can stall an SSH TCP forwarder waiting for delayed ACK");
    let decoded = read_frame(&mut std::io::Cursor::new(output.bytes), &[17; 32]).unwrap();
    assert_eq!(decoded.connection, frame.connection);
    assert!(matches!(decoded.body, Message::Request(Request::Observe)));
}
#[test]
fn authenticated_frames_reject_tamper_version_oversize_and_replay() {
    let key = [17u8; 32];
    let frame = Envelope {
        version: WIRE_VERSION,
        connection: "boot:nonce".into(),
        principal: "policy".into(),
        sequence: 1,
        sent_at_ns: 100,
        expires_at_ns: 150,
        echo: None,
        body: Message::Request(Request::Observe),
    };
    let bytes = seal(&frame, &key).unwrap();
    assert_eq!(open(&bytes, &key).unwrap().sequence, 1);
    assert!(open(&bytes, &[18u8; 32]).is_err());
    let mut bad = bytes.clone();
    bad[10] ^= 1;
    assert!(open(&bad, &key).is_err());
    let mut old = frame.clone();
    old.version = 2;
    assert!(open(&seal(&old, &key).unwrap(), &key).is_err());
    assert!(open(&vec![0; MAX_FRAME + 1], &key).is_err());
    let mut replay = ReplayGuard::default();
    replay.accept(1).unwrap();
    assert!(replay.accept(1).is_err());
    assert!(replay.accept(0).is_err());
    replay.accept(2).unwrap();
}
#[test]
fn clock_bounds_are_conservative_and_never_rejuvenate_samples() {
    // Runtime [1000,1040], PC [100,110] gives runtime-PC offset [900,930].
    let c = ClockMapping::from_exchange(1000, 100, 110, 1040, 1040).unwrap();
    assert_eq!(c.offset_bounds(), (900, 930));
    assert!(c.map_oldest(105, 1040).unwrap() <= 1005);
    assert!(c.map_deadline(130, 1040).unwrap() <= 1030);
    assert!(c.map_oldest(105, 1040 + CLOCK_MAX_AGE_NS + 1).is_err());
    assert!(ClockMapping::from_exchange(1000, 110, 100, 1040, 1040).is_err());
}
#[test]
fn every_payload_has_one_version_domain_and_no_remote_qualification() {
    let binding = serde_json::json!({
        "robot_id":"q1","hardware_profile":"hw","model_package":"model",
        "runtime_session":"boot","control_epoch":1,"task_id":"task",
        "task_generation":1,"model_generation":1,"mode":"motion","source":null
    });
    let valid = serde_json::json!({"kind":"prepare","binding":binding});
    assert!(serde_json::from_value::<Request>(valid.clone()).is_ok());
    let mut raw = valid;
    raw["qualification"] = serde_json::json!({"valid":true});
    assert!(serde_json::from_value::<Request>(raw).is_err());
    let c = ClockMapping::from_exchange(1000, 100, 100, 2000, 2000).unwrap();
    assert_eq!(c.offset_bounds(), (900, 1900));
    assert!(c.map_deadline(200, 2200).unwrap() < 1100);
    assert!(ClockMapping::from_exchange(200, 100, 100, 100, 100).is_err());
}
#[test]
fn inconsistent_clock_exchange_cannot_reset_an_existing_mapping() {
    let mut c = ClockMapping::from_exchange(1000, 100, 110, 1040, 1040).unwrap();
    let consistent = ClockMapping::from_exchange(1050, 150, 160, 1080, 1080).unwrap();
    c.refine(consistent, 1080).unwrap();
    let jumped = ClockMapping::from_exchange(1090, 1, 2, 1100, 1100).unwrap();
    assert!(c.refine(jumped, 1100).is_err());
}
#[test]
fn supervised_stop_confirmation_carries_its_explicit_basis() {
    let value=serde_json::json!({"runtime_session":"r","runtime_received_ns":1,"state":"disarmed",
        "observation":null,"receipt":null,"stopped":true,"error":null,
        "stop_confirmation_basis":"sdk_publication_compatibility"});
    let decoded:Result<edge_core::execution_wire::Response,_>=serde_json::from_value(value);
    assert!(decoded.is_ok(),"compatibility stop must retain explicit provenance");
}
