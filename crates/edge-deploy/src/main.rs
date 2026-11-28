use clap::{Parser, Subcommand};
use edge_deploy::{Deployment, MAX_CONFIG_BYTES};
use std::{io::Read, path::PathBuf, process::ExitCode, time::Duration};

#[derive(Parser)]
#[command(about = "Deployment topology validator and local synthetic software stack supervisor")]
struct Args {
    #[command(subcommand)]
    command: Command,
}
#[derive(Subcommand)]
enum Command {
    Stack {
        #[command(subcommand)]
        command: StackCommand,
    },
    Validate {
        file: PathBuf,
    },
    Plan {
        file: PathBuf,
        #[arg(long, default_value = ".")]
        root: PathBuf,
    },
}
#[derive(Subcommand)]
enum StackCommand {
    Validate {
        file: PathBuf,
    },
    Preflight {
        file: PathBuf,
        #[arg(long, default_value = ".")]
        root: PathBuf,
        #[arg(long, default_value = "target/debug")]
        bin_dir: PathBuf,
    },
    Run {
        file: Option<PathBuf>,
        #[arg(long, default_value = ".")]
        root: PathBuf,
        #[arg(long, default_value = "target/debug")]
        bin_dir: PathBuf,
        #[arg(long)]
        state_dir: PathBuf,
    },
    Status {
        #[arg(long)]
        state_dir: PathBuf,
    },
    Stop {
        #[arg(long)]
        state_dir: PathBuf,
        #[arg(long, default_value_t = 120000)]
        timeout_ms: u64,
    },
    Stage {
        file: PathBuf,
        #[arg(long)]
        release: String,
        #[arg(long, default_value = ".")]
        root: PathBuf,
        #[arg(long, default_value = "target/debug")]
        bin_dir: PathBuf,
        #[arg(long)]
        state_dir: PathBuf,
    },
    Activate {
        release: String,
        #[arg(long)]
        state_dir: PathBuf,
    },
    Revert {
        #[arg(long)]
        state_dir: PathBuf,
    },
}
fn stack_run(command: StackCommand) -> Result<bool, String> {
    use edge_deploy::software_stack::{self as stack, SoftwareStack};
    match command {
        StackCommand::Validate { file } => {
            let s = SoftwareStack::load(&file)?;
            println!(
                "{}",
                serde_json::json!({"valid":true,"automatic_motion_resume":false,"startup_order":s.startup_order()?})
            );
        }
        StackCommand::Preflight {
            file,
            root,
            bin_dir,
        } => {
            let s = SoftwareStack::load(&file)?;
            s.preflight(&root, &bin_dir)?;
            println!(
                "{}",
                serde_json::json!({"preflight":true,"spawned":false,"startup_order":s.startup_order()?})
            );
        }
        StackCommand::Run {
            file,
            root,
            bin_dir,
            state_dir,
        } => {
            if let Some(file) = file {
                stack::run(&SoftwareStack::load(&file)?, &root, &bin_dir, &state_dir)?
            } else {
                stack::run_active(&state_dir)?
            }
        }
        StackCommand::Status { state_dir } => println!("{}", stack::status(&state_dir)?),
        StackCommand::Stop {
            state_dir,
            timeout_ms,
        } => {
            if !(25..=120000).contains(&timeout_ms) {
                return Err("timeout-ms must be 25..120000".into());
            }
            stack::request_stop(&state_dir, Duration::from_millis(timeout_ms))?;
            println!("{}", serde_json::json!({"stopped":true}));
        }
        StackCommand::Stage {
            file,
            release,
            root,
            bin_dir,
            state_dir,
        } => {
            stack::stage(
                SoftwareStack::load(&file)?,
                &root,
                &bin_dir,
                &state_dir,
                &release,
            )?;
            println!("{}", serde_json::json!({"staged":release}));
        }
        StackCommand::Activate { release, state_dir } => {
            stack::activate(&state_dir, &release)?;
            println!("{}", serde_json::json!({"active":release,"started":false}));
        }
        StackCommand::Revert { state_dir } => {
            stack::revert(&state_dir)?;
            println!("{}", serde_json::json!({"reverted":true,"started":false}));
        }
    }
    Ok(true)
}
fn run(args: Args) -> Result<bool, String> {
    let command = match args.command {
        Command::Stack { command } => return stack_run(command),
        command => command,
    };
    let file = match &command {
        Command::Stack { .. } => unreachable!(),
        Command::Validate { file } | Command::Plan { file, .. } => file,
    };
    let mut input = String::new();
    std::fs::File::open(file)
        .map_err(|e| e.to_string())?
        .take((MAX_CONFIG_BYTES + 1) as u64)
        .read_to_string(&mut input)
        .map_err(|e| e.to_string())?;
    let deployment = Deployment::parse(&input)?;
    match command {
        Command::Stack { .. } => unreachable!(),
        Command::Validate { .. } => {
            let order = deployment.startup_order().map_err(|e| e.join("\n"))?;
            println!(
                "{}",
                serde_json::json!({"valid_topology":true,"executable":false,"robot_id":deployment.robot.id,"startup_order":order})
            );
            Ok(true)
        }
        Command::Plan { root, .. } => {
            let plan = deployment.plan(&root);
            println!(
                "{}",
                serde_json::to_string_pretty(&plan).map_err(|e| e.to_string())?
            );
            Ok(plan.executable)
        }
    }
}
fn main() -> ExitCode {
    match run(Args::parse()) {
        Ok(true) => ExitCode::SUCCESS,
        Ok(false) => ExitCode::from(2),
        Err(error) => {
            eprintln!("{}", serde_json::json!({"error":error}));
            ExitCode::from(2)
        }
    }
}
