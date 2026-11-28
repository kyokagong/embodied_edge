//! One-shot CPU ONNX benchmark. No runtime client, SDK, ROS, or command publisher.
use clap::Parser;
use ndarray::Array2;
use ndarray_npy::NpzReader;
use ort::{session::Session, value::Tensor};
use sha2::{Digest, Sha256};
use std::{
    fs::File,
    path::{Path, PathBuf},
    time::{Duration, Instant},
};

#[derive(Parser)]
struct Options {
    #[arg(long)]
    model: PathBuf,
    #[arg(long)]
    inputs: PathBuf,
    #[arg(long)]
    report: PathBuf,
    #[arg(long,default_value_t=2,value_parser=clap::value_parser!(u32).range(1..=4))]
    threads: u32,
    #[arg(long,default_value_t=1000,value_parser=clap::value_parser!(u32).range(1..=100_000))]
    runs: u32,
    #[arg(long, default_value_t = 50)]
    warmup: u32,
    #[arg(long, default_value_t = 20)]
    interval_ms: u64,
}
fn digest(path: &Path) -> Result<String, String> {
    use std::io::Read;
    let mut file = File::open(path).map_err(|e| e.to_string())?;
    let mut hash = Sha256::new();
    let mut buffer = [0; 65536];
    loop {
        let n = file.read(&mut buffer).map_err(|e| e.to_string())?;
        if n == 0 {
            break;
        }
        hash.update(&buffer[..n]);
    }
    Ok(format!("{:x}", hash.finalize()))
}
fn run(o: Options) -> Result<(), String> {
    let mut session = Session::builder()
        .map_err(|e| e.to_string())?
        .with_intra_threads(o.threads as usize)
        .map_err(|e| e.to_string())?
        .with_inter_threads(1)
        .map_err(|e| e.to_string())?
        .with_intra_op_spinning(false)
        .map_err(|e| e.to_string())?
        .with_inter_op_spinning(false)
        .map_err(|e| e.to_string())?
        .commit_from_file(&o.model)
        .map_err(|e| e.to_string())?;
    if session.inputs.len() != 3
        || session.outputs.len() != 1
        || session.outputs[0].name != "action_motion"
    {
        return Err("expected_motion_only_graph".into());
    }
    for (name, width) in [
        ("obs_history", 930),
        ("goal_motion", 670),
        ("ref_feedback", 160),
    ] {
        let input = session
            .inputs
            .iter()
            .find(|i| i.name == name)
            .ok_or("missing_motion_input")?;
        if !matches!(&input.input_type, ort::value::ValueType::Tensor { ty, shape, .. }
            if *ty == ort::tensor::TensorElementType::Float32 && shape.as_ref() == [1,width])
        {
            return Err("motion_input_signature_mismatch".into());
        }
    }
    let mut archive = NpzReader::new(File::open(&o.inputs).map_err(|e| e.to_string())?)
        .map_err(|e| e.to_string())?;
    let history: Array2<f32> = archive.by_name("obs_history").map_err(|e| e.to_string())?;
    let motion: Array2<f32> = archive.by_name("goal_motion").map_err(|e| e.to_string())?;
    let feedback: Array2<f32> = archive.by_name("ref_feedback").map_err(|e| e.to_string())?;
    let expected: Array2<f32> = archive
        .by_name("motion_expected")
        .map_err(|e| e.to_string())?;
    let count = history.nrows();
    if count == 0
        || history.shape() != [count, 930]
        || motion.shape() != [count, 670]
        || feedback.shape() != [count, 160]
        || expected.shape() != [count, 29]
    {
        return Err("benchmark_input_shape_mismatch".into());
    }
    let mut inputs = Vec::with_capacity(count);
    for row in 0..count {
        if history
            .row(row)
            .iter()
            .chain(motion.row(row).iter())
            .chain(feedback.row(row).iter())
            .chain(expected.row(row).iter())
            .any(|x| !x.is_finite())
        {
            return Err("nonfinite_benchmark_input".into());
        }
        inputs.push([
            Tensor::from_array(([1, 930], history.row(row).to_vec())).map_err(|e| e.to_string())?,
            Tensor::from_array(([1, 670], motion.row(row).to_vec())).map_err(|e| e.to_string())?,
            Tensor::from_array(([1, 160], feedback.row(row).to_vec()))
                .map_err(|e| e.to_string())?,
        ]);
    }
    let mut maximum_error = 0f32;
    for (row, input) in inputs.iter().enumerate() {
        let output=session.run(ort::inputs!{"obs_history"=>&input[0],"goal_motion"=>&input[1],"ref_feedback"=>&input[2]}).map_err(|e|e.to_string())?;
        let (shape, values) = output["action_motion"]
            .try_extract_tensor::<f32>()
            .map_err(|e| e.to_string())?;
        if shape.as_ref() != [1, 29] || values.iter().any(|x| !x.is_finite()) {
            return Err("invalid_motion_output".into());
        }
        for (j, value) in values.iter().enumerate() {
            maximum_error = maximum_error.max((value - expected[[row, j]]).abs());
        }
    }
    if maximum_error > 1e-4 {
        return Err(format!("motion_parity_failed:{maximum_error}"));
    }
    let mut timings = Vec::with_capacity(o.runs as usize);
    let mut spans = Vec::with_capacity(o.runs as usize);
    let mut previous = None;
    let period = Duration::from_millis(o.interval_ms);
    for index in 0..o.warmup as usize + o.runs as usize {
        let input = &inputs[index % inputs.len()];
        let start = Instant::now();
        let output=session.run(ort::inputs!{"obs_history"=>&input[0],"goal_motion"=>&input[1],"ref_feedback"=>&input[2]}).map_err(|e|e.to_string())?;
        let elapsed = start.elapsed();
        let (shape, values) = output["action_motion"]
            .try_extract_tensor::<f32>()
            .map_err(|e| e.to_string())?;
        if shape.as_ref() != [1, 29] || values.iter().any(|x| !x.is_finite()) {
            return Err("invalid_motion_output".into());
        }
        if index >= o.warmup as usize {
            timings.push(elapsed.as_secs_f64() * 1000.);
            if let Some(previous) = previous {
                spans.push(start.duration_since(previous).as_secs_f64() * 1000.);
            }
            previous = Some(start);
        }
        // Pace onsets without catch-up bursts; a slow call still completes.
        if let Some(remaining) = period.checked_sub(start.elapsed()) {
            std::thread::sleep(remaining);
        }
    }
    let mean = timings.iter().sum::<f64>() / timings.len() as f64;
    let over = timings.iter().filter(|t| **t > 20.).count();
    timings.sort_by(f64::total_cmp);
    let p = |percent: usize| timings[(timings.len() - 1) * percent / 100];
    let report = serde_json::json!({"schema":"onnx-motion-benchmark/v1","architecture":std::env::consts::ARCH,
        "model":o.model,"model_sha256":digest(&o.model)?,"inputs_sha256":digest(&o.inputs)?,
        "ort_library":std::env::var("ORT_DYLIB_PATH").ok(),"provider":"CPUExecutionProvider","precision":"float32","batch":1,
        "intra_threads":o.threads,"inter_threads":1,"spinning":false,"input_samples":count,"parity_max_abs_error":maximum_error,
        "warmup":o.warmup,"runs":o.runs,"requested_interval_ms":o.interval_ms,"mean_ms":mean,"p50_ms":p(50),"p95_ms":p(95),"p99_ms":p(99),"max_ms":p(100),
        "over_20ms":over,"observed_call_rate_hz":(!spans.is_empty()).then(||1000.*spans.len() as f64/spans.iter().sum::<f64>()),
        "timing_scope":"preallocated input views + synchronous session.run; excludes feature construction, RPC and SDK",
        "samples_ms":timings,"hardware_commands_sent":false,"human_model_loaded":false});
    std::fs::write(
        &o.report,
        serde_json::to_vec_pretty(&report).map_err(|e| e.to_string())?,
    )
    .map_err(|e| e.to_string())?;
    println!(
        "{}",
        serde_json::json!({"mean_ms":mean,"p50_ms":p(50),"p95_ms":p(95),"p99_ms":p(99),"max_ms":p(100),"over_20ms":over,"runs":o.runs,"threads":o.threads,"parity_max_abs_error":maximum_error,"hardware_commands_sent":false})
    );
    Ok(())
}
fn main() {
    if let Err(error) = run(Options::parse()) {
        eprintln!("onnx-motion-bench: {error}");
        std::process::exit(1);
    }
}
