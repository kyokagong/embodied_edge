//! One generic process; the config selects the supported policy contract and model package.
use clap::Parser;
use policy_runner::service_rpc;
use std::{
    path::PathBuf,
    sync::atomic::{AtomicBool, Ordering},
};
#[derive(Parser)]
struct Args {
    #[arg(long)]
    config: PathBuf,
    #[arg(long)]
    socket: PathBuf,
    #[arg(long)]
    adapter: Option<String>,
}
static SHUTDOWN: AtomicBool = AtomicBool::new(false);
extern "C" fn stop(_: libc::c_int) {
    SHUTDOWN.store(true, Ordering::Release);
}
fn main() {
    if let Err(error) = run() {
        eprintln!("policy-runner: {error}");
        std::process::exit(1);
    }
}
fn run() -> Result<(), String> {
    let args = Args::parse();
    unsafe {
        let mut action: libc::sigaction = std::mem::zeroed();
        action.sa_sigaction = stop as *const () as usize;
        libc::sigemptyset(&mut action.sa_mask);
        for signal in [libc::SIGINT, libc::SIGTERM] {
            if libc::sigaction(signal, &action, std::ptr::null_mut()) != 0 {
                return Err(std::io::Error::last_os_error().to_string());
            }
        }
    }
    service_rpc::run_file_with_adapter(&args.config, &args.socket, args.adapter.as_deref(), &SHUTDOWN)
}
