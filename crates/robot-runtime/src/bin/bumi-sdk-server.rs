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
        libc::signal(libc::SIGTERM, stop as *const () as usize);
        libc::signal(libc::SIGINT, stop as *const () as usize);
    }
    if let Err(e) = robot_runtime::adapters::bumi::run(&args.config, &args.socket, &SHUTDOWN) {
        eprintln!("bumi-sdk-server: {e}");
        std::process::exit(1);
    }
}
