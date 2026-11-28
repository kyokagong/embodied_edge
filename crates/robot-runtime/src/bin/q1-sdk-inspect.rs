//! Read-only real SDK inspection. No command publisher is compiled into this path.
use clap::Parser;
use robot_runtime::q1_sdk_source::{ros::Q1RosSource, runtime_now_ns, SourceConfig};
use std::{
    path::PathBuf,
    time::{Duration, Instant},
};
#[derive(Parser)]
#[command(about = "Read-only Q1 SDK joint/IMU inspection; never publishes actuator commands")]
struct Args {
    #[arg(long)]
    config: PathBuf,
    #[arg(long, default_value_t = 10)]
    seconds: u64,
}
fn main() {
    if let Err(e) = run() {
        eprintln!("{e}");
        std::process::exit(1);
    }
}
fn run() -> Result<(), String> {
    let args = Args::parse();
    if args.seconds == 0 || args.seconds > 3600 {
        return Err("seconds_requires_1_to_3600".into());
    }
    let data = std::fs::read(args.config).map_err(|e| e.to_string())?;
    if data.len() > 64 * 1024 {
        return Err("source_config_too_large".into());
    }
    let config: SourceConfig = serde_json::from_slice(&data).map_err(|e| e.to_string())?;
    config.validate()?;
    let mut node = r2r::Node::create(
        r2r::Context::create().map_err(|e| e.to_string())?,
        "q1_sdk_inspect",
        "",
    )
    .map_err(|e| e.to_string())?;
    let mut source = Q1RosSource::connect(&mut node, config)?;
    let start = Instant::now();
    let mut report = Instant::now();
    while start.elapsed() < Duration::from_secs(args.seconds) {
        let now = runtime_now_ns();
        source.poll(&mut node, now);
        if report.elapsed() >= Duration::from_millis(100) {
            println!(
                "{}",
                serde_json::to_string(&source.cache.diagnostics(now)).map_err(|e| e.to_string())?
            );
            report = Instant::now();
        }
        std::thread::sleep(Duration::from_millis(2));
    }
    println!(
        "{}",
        serde_json::to_string(&source.cache.diagnostics(runtime_now_ns()))
            .map_err(|e| e.to_string())?
    );
    Ok(())
}
