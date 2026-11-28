//! Read-only CPU parity; never connects to a robot or an actuator service.
use clap::Parser;
use ndarray::{Array1, Array2};
use ndarray_npy::NpzReader;
use policy_runner::adapters::blinkmorph::{
    model::{Input, Mode, Model},
    package::Package,
};
use serde_json::json;
use std::{fs::File, path::PathBuf, time::Instant};
#[derive(Parser)]
struct Options {
    #[arg(long)]
    package: PathBuf,
    #[arg(long, default_value = "q1")]
    robot: String,
    #[arg(long)]
    report: Option<PathBuf>,
}
fn run(o: Options) -> Result<(), String> {
    let p = Package::load(&o.package, &o.robot)?;
    let mut m = Model::load(&p, 2)?;
    let mut z = NpzReader::new(
        File::open(p.verified_file(&format!("validation/{}-parity-inputs.npz", o.robot))?)
            .map_err(|e| e.to_string())?,
    )
    .map_err(|e| e.to_string())?;
    let mut expected = NpzReader::new(
        File::open(p.verified_file(&format!("validation/{}-ort-output.npz", o.robot))?)
            .map_err(|e| e.to_string())?,
    )
    .map_err(|e| e.to_string())?;
    let h: Array2<f32> = z.by_name("obs_history").map_err(|e| e.to_string())?;
    let motion: Array2<f32> = z.by_name("goal_motion").map_err(|e| e.to_string())?;
    let human: Array2<f32> = z.by_name("goal_human").map_err(|e| e.to_string())?;
    let heading: Array2<f32> = z.by_name("human_heading").map_err(|e| e.to_string())?;
    let points: Array2<bool> = z.by_name("human_point_mask").map_err(|e| e.to_string())?;
    let frames: Array2<bool> = z.by_name("human_frame_mask").map_err(|e| e.to_string())?;
    let hm: Array1<bool> = z.by_name("human_heading_mask").map_err(|e| e.to_string())?;
    if h.shape() != [4, 930]
        || motion.shape() != [4, 670]
        || human.shape() != [4, 2160]
        || heading.shape() != [4, 60]
        || points.shape() != [4, 24]
        || frames.shape() != [4, 10]
        || hm.len() != 4
    {
        return Err("Unexpected golden shapes".into());
    }
    let mut error = 0f32;
    let mut times = vec![];
    for (mode, name) in [
        (Mode::Motion, "action_motion"),
        (Mode::HumanH1, "action_human"),
    ] {
        let y: Array2<f32> = expected.by_name(name).map_err(|e| e.to_string())?;
        if y.shape() != [4, 29] || y.iter().any(|v| !v.is_finite()) {
            return Err("Invalid expected output".into());
        }
        for i in 0..4 {
            let x = Input {
                history: h.row(i).to_vec(),
                motion: motion.row(i).to_vec(),
                human: human.row(i).to_vec(),
                heading: heading.row(i).to_vec(),
                points: std::array::from_fn(|j| points[[i, j]]),
                frames: std::array::from_fn(|j| frames[[i, j]]),
                heading_valid: hm[i],
            };
            let start = Instant::now();
            let a = m.infer(&x, mode)?;
            times.push(start.elapsed().as_secs_f64() * 1000.);
            for j in 0..29 {
                let e = (a[j] - y[[i, j]]).abs();
                error = error.max(e);
                if e > 1e-4 {
                    return Err(format!("Parity error {name} row{i} column{j}: {e}"));
                }
            }
        }
    }
    times.sort_by(f64::total_cmp);
    let r = json!({"robot":p.robot,"model_sha256":p.model_sha,"metadata_sha256":p.json_sha,"samples_per_head":4,"heads":2,"max_abs_error":error,"latency_ms":{"p50":times[4],"max":times[7]},"provider":"CPUExecutionProvider","hardware_command_sent":false,"closed_loop_qualified":false,"hardware_qualified":false});
    let text = serde_json::to_string_pretty(&r).map_err(|e| e.to_string())?;
    if let Some(file) = o.report {
        std::fs::write(file, &text).map_err(|e| e.to_string())?
    }
    println!("{text}");
    Ok(())
}
fn main() {
    if let Err(e) = run(Options::parse()) {
        eprintln!("blinkmorph-check: {e}");
        std::process::exit(2)
    }
}
