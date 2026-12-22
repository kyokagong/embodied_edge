use clap::Parser;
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
}

static SHUTDOWN: AtomicBool = AtomicBool::new(false);

extern "C" fn stop(_: libc::c_int) {
    SHUTDOWN.store(true, Ordering::Release);
}

fn main() {
    let args = Args::parse();
    unsafe {
        let mut action: libc::sigaction = std::mem::zeroed();
        action.sa_sigaction = stop as *const () as usize;
        libc::sigemptyset(&mut action.sa_mask);
        for signal in [libc::SIGINT, libc::SIGTERM] {
            let _ = libc::sigaction(signal, &action, std::ptr::null_mut());
        }
    }
    if let Err(e) = robot_runtime::adapters::x2::run(&args.config, &args.socket, &SHUTDOWN) {
        eprintln!("x2-sdk-server: {e}");
        std::process::exit(1);
    }
}
