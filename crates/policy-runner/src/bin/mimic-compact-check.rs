//! Offline numerical contract check; no runtime connection or robot writer.
use clap::Parser;
use ndarray::Array2;
use ndarray_npy::NpzReader;
use policy_runner::adapters::blinkmorph::{
    compact,
    model::{Input, Mode, Model},
};
use std::{fs::File, path::PathBuf};
#[derive(Parser)]
struct Options {
    #[arg(long)]
    package: PathBuf,
    #[arg(long)]
    report: PathBuf,
    #[arg(long, default_value_t = 1)]
    threads: usize,
    /// Local NPZ containing recorded obs_history, goal_motion, ref_feedback, motion_expected.
    #[arg(long)]
    replay_inputs: Option<PathBuf>,
    #[arg(long, default_value_t = 0)]
    benchmark_runs: usize,
}
fn replay_benchmark(
    model: &mut Model,
    path: &PathBuf,
    runs: usize,
) -> Result<serde_json::Value, String> {
    let mut archive =
        NpzReader::new(File::open(path).map_err(|e| e.to_string())?).map_err(|e| e.to_string())?;
    let history: Array2<f32> = archive.by_name("obs_history").map_err(|e| e.to_string())?;
    let motion: Array2<f32> = archive.by_name("goal_motion").map_err(|e| e.to_string())?;
    let feedback: Array2<f32> = archive.by_name("ref_feedback").map_err(|e| e.to_string())?;
    let expected: Array2<f32> = archive
        .by_name("motion_expected")
        .map_err(|e| e.to_string())?;
    let rows = history.nrows();
    if rows == 0
        || history.shape() != [rows, 930]
        || motion.shape() != [rows, 670]
        || feedback.shape() != [rows, 160]
        || expected.shape() != [rows, 29]
    {
        return Err("replay_input_shape_mismatch".into());
    }
    let samples: Vec<_> = (0..rows)
        .map(|row| {
            (
                Input {
                    history: history.row(row).to_vec(),
                    motion: motion.row(row).to_vec(),
                    human: vec![0.; 2160],
                    heading: vec![0.; 60],
                    points: [false; 24],
                    frames: [false; 10],
                    heading_valid: false,
                },
                <[f32; 160]>::try_from(feedback.row(row).to_vec()).unwrap(),
            )
        })
        .collect();
    let mut max_error = 0f32;
    for (row, (input, fb)) in samples.iter().enumerate() {
        let action = model.infer_with_ref_feedback(input, Mode::Motion, fb)?;
        for (i, value) in action.iter().enumerate() {
            max_error = max_error.max((value - expected[[row, i]]).abs());
        }
    }
    if max_error > 1e-4 {
        return Err(format!("recorded_replay_mismatch:{max_error}"));
    }
    let mut timings = Vec::with_capacity(runs);
    for index in 0..runs {
        let (input, fb) = &samples[index % samples.len()];
        let start = std::time::Instant::now();
        std::hint::black_box(model.infer_with_ref_feedback(input, Mode::Motion, fb)?);
        timings.push(start.elapsed().as_secs_f64() * 1000.);
    }
    timings.sort_by(f64::total_cmp);
    let percentile = |p: usize| {
        timings
            .get(timings.len().saturating_sub(1) * p / 100)
            .copied()
    };
    Ok(
        serde_json::json!({"recorded_samples":rows,"max_abs_error":max_error,"benchmark_runs":runs,
        "mean_ms":(!timings.is_empty()).then(||timings.iter().sum::<f64>()/timings.len() as f64),
        "p50_ms":percentile(50),"p95_ms":percentile(95),"p99_ms":percentile(99),
        "max_ms":timings.last(),"benchmark_host":std::env::consts::ARCH,"robot_commands_sent":false}),
    )
}
fn run(o: Options) -> Result<(), String> {
    let formal = if o.package.join("release.json").exists() {
        use policy_runner::adapters::blinkmorph::{
            compact_live,
            features::RobotProfile,
            package::{Package, PackageTrust},
            reference, release,
            standing::StandingPlan,
        };
        let manifest: release::Manifest = serde_json::from_reader(
            File::open(o.package.join("release.json")).map_err(|e| e.to_string())?,
        )
        .map_err(|e| e.to_string())?;
        let trust = PackageTrust {
            source_manifest_sha256: manifest.source_manifest_sha256,
            model_sha256: manifest.model_sha256,
            metadata_sha256: manifest.metadata_sha256,
        };
        let checked = release::open_pinned(&o.package, &trust)?;
        let package = Package::load_pinned(&o.package.join("bundle"), "q1", &trust)?;
        let profile = RobotProfile::from_json(&package.metadata)?;
        let clips = reference::load(&package)?;
        let (half, seated) =
            reference::load_standing_windows(&package)?.ok_or("compact_standing_plan_missing")?;
        StandingPlan::with_seated(&profile, half, seated)?;
        reference::load_teleop_neutral(&package)?.ok_or("compact_human_neutral_missing")?;
        let geometry = compact_live::check_reference_geometry(&package)?;
        let model = Model::load_split(&package, o.threads, None)?;
        Some((
            package,
            model,
            serde_json::json!({"release_id":checked.release_id,"motion_clips":clips.iter().map(|c|&c.name).collect::<Vec<_>>(),"fk":geometry,"standing_plan_loaded":true,"paired_human_neutral_loaded":true}),
        ))
    } else {
        None
    };
    let (p, mut m, formal_report) = if let Some((package, model, report)) = formal {
        (package.compact_source()?, model, report)
    } else {
        let p = compact::Package::load(&o.package)?;
        let model = Model::load_compact(&p, o.threads)?;
        (p, model, serde_json::Value::Null)
    };
    let mut z = NpzReader::new(
        File::open(p.file("model/q1/verification/inputs.npz")?).map_err(|e| e.to_string())?,
    )
    .map_err(|e| e.to_string())?;
    let mut read =
        |name: &str| -> Result<Array2<f32>, String> { z.by_name(name).map_err(|e| e.to_string()) };
    let history = read("obs_history")?;
    let motion = read("goal_motion")?;
    let human = read("goal_human")?;
    let heading = read("human_heading")?;
    let feedback = read("ref_feedback")?;
    let expected_motion = read("motion_expected")?;
    let expected_human = read("human_h1_expected")?;
    for (data, width) in [
        (&history, 930),
        (&motion, 670),
        (&human, 2160),
        (&heading, 60),
        (&feedback, 160),
        (&expected_motion, 29),
        (&expected_human, 29),
    ] {
        if data.shape() != [260, width] {
            return Err("compact_verification_shape_mismatch".into());
        }
    }
    let mut max_error = 0f32;
    let mut first = None;
    for row in 0..260 {
        let input = Input {
            history: history.row(row).to_vec(),
            motion: motion.row(row).to_vec(),
            human: human.row(row).to_vec(),
            heading: heading.row(row).to_vec(),
            points: std::array::from_fn(|i| [0, 7, 8, 20, 21].contains(&i)),
            frames: std::array::from_fn(|i| i == 0),
            heading_valid: true,
        };
        let fb: [f32; 160] = feedback
            .row(row)
            .to_vec()
            .try_into()
            .map_err(|_| "feedback_width")?;
        for (mode, expected) in [
            (Mode::Motion, &expected_motion),
            (Mode::HumanH1, &expected_human),
        ] {
            let got = m.infer_with_ref_feedback(&input, mode, &fb)?;
            for i in 0..29 {
                let error = (got[i] - expected[[row, i]]).abs();
                max_error = max_error.max(error);
                if error > 1e-4 {
                    return Err(format!(
                        "compact_parity_failed:row={row},mode={mode:?},joint={i},error={error}"
                    ));
                }
            }
        }
        if row == 0 {
            first = Some((input, fb));
        }
    }
    let (input, fb) = first.ok_or("missing_validation_sample")?;
    if m.infer(&input, Mode::Motion).err().as_deref()
        != Some("mimic_compact_requires_dynamic_ref_feedback")
    {
        return Err("compact_feedback_was_not_required".into());
    }
    // The deployed graph's NaN guard must reject every missing current effector.
    let mut rejected = 0;
    for body in 0..4 {
        let mut bad = fb;
        bad[144 + body] = 0.;
        for mode in [Mode::Motion, Mode::HumanH1] {
            if m.infer_with_ref_feedback(&input, mode, &bad)
                .err()
                .as_deref()
                != Some("Invalid policy output")
            {
                return Err("compact_invalid_current_feedback_guard_missing".into());
            }
            rejected += 1;
        }
    }
    let replay = o
        .replay_inputs
        .as_ref()
        .map(|path| replay_benchmark(&mut m, path, o.benchmark_runs))
        .transpose()?;
    let report = serde_json::json!({"replay":replay,"threads":o.threads,"formal_package":formal_report,"architecture":std::env::consts::ARCH,"model_identity":m.identity(),"samples_per_head":260,"heads":2,
        "max_abs_error":max_error,"invalid_current_effector_cases_rejected":rejected,"missing_feedback_rejected":true,
        "hardware_commands_sent":false,"plant_simulation":false,"live_state_inputs_verified":false,"physical_balance_qualified":false});
    std::fs::write(
        &o.report,
        serde_json::to_vec_pretty(&report).map_err(|e| e.to_string())?,
    )
    .map_err(|e| e.to_string())?;
    println!("{}", report);
    Ok(())
}
fn main() {
    if let Err(e) = run(Options::parse()) {
        eprintln!("mimic-compact-check: {e}");
        std::process::exit(2);
    }
}
