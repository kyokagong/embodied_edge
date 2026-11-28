//! Loopback-only RPC benchmark with a synthetic publisher; no SDK or ROS.
use edge_core::{execution::*, execution_wire::*};
use robot_runtime::execution_v3::*;
use std::{
    net::TcpListener,
    sync::{
        atomic::{AtomicBool, AtomicU64, Ordering},
        Arc,
    },
    time::{Duration, Instant},
};

struct BenchPublisher {
    mock: MockPublisher,
    calls: Arc<AtomicU64>,
    diagnostic_us: u64,
}
impl Publisher for BenchPublisher {
    fn is_physical(&self) -> bool {
        false
    }
    fn execution_diagnostics(&self, _: u64) -> Option<serde_json::Value> {
        self.calls.fetch_add(1, Ordering::Relaxed);
        if self.diagnostic_us > 0 {
            std::thread::sleep(Duration::from_micros(self.diagnostic_us));
        }
        Some(
            serde_json::json!({"hardware_profile":"mock-hardware","execution_scope":{"kind":"software_benchmark","lower":vec![-4.;22],"upper":vec![4.;22]},"authority":{"model_writable":true},"blockers":[],"fixture_values":vec![0.0123456789;128]}),
        )
    }
    fn observe(&mut self, s: &str, n: u64) -> Result<Observation, String> {
        self.mock.observe(s, n)
    }
    fn publish(&mut self, t: &Target, n: u64, d: u64) -> Result<[f32; 22], String> {
        self.mock.publish(t, n, d)
    }
    fn protective_exit(&mut self, p: &str, d: u64, n: u64) -> Result<bool, String> {
        self.mock.protective_exit(p, d, n)
    }
}
fn main() -> Result<(), String> {
    let args: Vec<String> = std::env::args().collect();
    let cycles: usize = args.get(1).map(|x| x.parse().unwrap()).unwrap_or(500);
    let cost = args.get(2).map(|x| x.parse().unwrap()).unwrap_or(0);
    let listener = TcpListener::bind("127.0.0.1:0").map_err(|e| e.to_string())?;
    let address = listener.local_addr().unwrap();
    let calls = Arc::new(AtomicU64::new(0));
    let counted = calls.clone();
    let quit = Arc::new(AtomicBool::new(false));
    let ending = quit.clone();
    let worker = std::thread::spawn(move || {
        let q = Qualification {
            robot_id: "q1".into(),
            hardware_profile: "mock-hardware".into(),
            model_package: "mock-model".into(),
            mode: Mode::Motion,
            validation_id: "software-only".into(),
            stop_profile: "mock-finite-stop".into(),
            valid_until_ns: u64::MAX / 2,
            max_target_age_ns: 80_000_000,
            max_observation_age_ns: 100_000_000,
            max_source_age_ns: 80_000_000,
            max_operator_lease_ns: 200_000_000,
            protective_exit_ns: 100_000_000,
            lower: [-4.; 22],
            upper: [4.; 22],
            max_command_delta: [0.; 22],
        };
        let rt = ChannelRuntime::new(
            "rpc-bench",
            BenchPublisher {
                mock: MockPublisher::new(),
                calls: counted,
                diagnostic_us: cost,
            },
            Some(q),
            None,
        )?;
        serve(
            listener,
            rt,
            ServerConfig {
                principal: "policy".into(),
                key: vec![7; 32],
                allow_non_loopback: false,
            },
            ending,
        )
    });
    let mut client = V3Client::connect(address, &[7; 32], "policy")?;
    let binding = Binding {
        robot_id: "q1".into(),
        hardware_profile: "mock-hardware".into(),
        model_package: "mock-model".into(),
        runtime_session: "rpc-bench".into(),
        control_epoch: 1,
        task_id: "bench".into(),
        task_generation: 1,
        model_generation: 1,
        mode: Mode::Motion,
        source: None,
    };
    let response = client.request(Request::Prepare {
        binding: binding.clone(),
    })?;
    assert!(response.error.is_none());
    let mut timings = Vec::new();
    for sequence in 1..=cycles as u64 {
        let started = Instant::now();
        let now = client.runtime_now_bounds()?.0;
        let response = client.request(Request::Permit {
            binding: binding.clone(),
            operator_expires_ns: now + 200_000_000,
            human: None,
        })?;
        if let Some(error) = response.error {
            return Err(error);
        }
        let observation = response.observation.ok_or("missing_observation")?;
        let now = client.runtime_now_bounds()?.0;
        let target = Target {
            version: 3,
            binding: binding.clone(),
            sequence,
            observation_sequence: observation.sequence,
            source_sequence: None,
            deadlines: Deadlines {
                generated_at_ns: now,
                target_expires_ns: now + 80_000_000,
                observation_expires_ns: now + 100_000_000,
                operator_expires_ns: now + 200_000_000,
                source_expires_ns: None,
            },
            native_target: [0.; 22],
            policy_action: [0.; 29],
            moving: false,
        };
        let response = client.request(Request::Target { target })?;
        if let Some(error) = response.error {
            return Err(error);
        }
        assert_eq!(response.receipt.unwrap().sequence, sequence);
        timings.push(started.elapsed().as_secs_f64() * 1000.);
        // Permit must use a newly observed sample, without inventing a sequence.
        std::thread::sleep(Duration::from_millis(2));
    }
    let response = client.request(Request::Fence { binding })?;
    assert!(response.stopped);
    drop(client);
    quit.store(true, Ordering::Release);
    worker.join().unwrap()?;
    timings.sort_by(f64::total_cmp);
    println!(
        "{}",
        serde_json::json!({"cycles":cycles,"diagnostic_fixture_delay_us":cost,"diagnostic_evaluations":calls.load(Ordering::Relaxed),
        "mean_ms":timings.iter().sum::<f64>()/cycles as f64,"p50_ms":timings[(cycles-1)/2],"p95_ms":timings[(cycles-1)*95/100],"max_ms":timings.last(),"robot_io":false,"synthetic_publisher":true})
    );
    Ok(())
}
