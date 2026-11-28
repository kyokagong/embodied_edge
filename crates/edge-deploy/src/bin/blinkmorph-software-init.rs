//! Prepare a local synthetic-only stack. Creates credentials but never starts any process.
use clap::Parser;
use std::{
    io::{Read, Write},
    os::unix::fs::{MetadataExt, OpenOptionsExt},
    path::{Path, PathBuf},
};
#[derive(Parser)]
struct Args {
    #[arg(long, default_value = ".")]
    root: PathBuf,
}
fn private_write(path: &Path, bytes: &[u8]) -> Result<(), String> {
    if path.exists() {
        let m = std::fs::symlink_metadata(path).map_err(|e| e.to_string())?;
        if !m.is_file()
            || m.mode() & 0o077 != 0
            || std::fs::read(path).map_err(|e| e.to_string())? != bytes
        {
            return Err(format!(
                "Existing private configuration differs: {}",
                path.display()
            ));
        }
        return Ok(());
    }
    let mut f = std::fs::OpenOptions::new()
        .create_new(true)
        .write(true)
        .mode(0o600)
        .open(path)
        .map_err(|e| e.to_string())?;
    f.write_all(bytes).map_err(|e| e.to_string())?;
    f.sync_all().map_err(|e| e.to_string())
}
fn key(path: &Path, hex: bool) -> Result<(), String> {
    if path.exists() {
        let m = std::fs::symlink_metadata(path).map_err(|e| e.to_string())?;
        if !m.is_file() || m.mode() & 0o077 != 0 || m.len() < 32 || m.len() > 4096 {
            return Err("Existing key must be a private regular file".into());
        }
        return Ok(());
    }
    let mut random = [0; 32];
    std::fs::File::open("/dev/urandom")
        .map_err(|e| e.to_string())?
        .read_exact(&mut random)
        .map_err(|e| e.to_string())?;
    if hex {
        private_write(
            path,
            random
                .iter()
                .map(|b| format!("{b:02x}"))
                .collect::<String>()
                .as_bytes(),
        )
    } else {
        private_write(path, &random)
    }
}
fn run(a: Args) -> Result<(), String> {
    let root = a.root.canonicalize().map_err(|e| e.to_string())?;
    let private = root.join(".local/blinkmorph");
    std::fs::create_dir_all(&private).map_err(|e| e.to_string())?;
    if !private
        .canonicalize()
        .map_err(|e| e.to_string())?
        .starts_with(&root)
    {
        return Err("Private directory escapes root".into());
    }
    key(&private.join("runtime.key"), false)?;
    key(&private.join("pico.token"), true)?;
    let pico = mocap_service::v2::fixture_config();
    private_write(
        &private.join("pico.synthetic.json"),
        &serde_json::to_vec_pretty(&pico).map_err(|e| e.to_string())?,
    )?;
    let policy = serde_json::json!({"package":"resources/policies/q1/blinkmorph/q1-blinkmorph-6000-16b375b0e98f3f80","runtime":"127.0.0.1:9733","key_file":".local/blinkmorph/runtime.key","principal":"policy","hardware_profile":"mock-hardware","environment":"mock","pico_state":"127.0.0.1:8773"});
    private_write(
        &private.join("console.mock.json"),
        &serde_json::to_vec_pretty(&policy).map_err(|e| e.to_string())?,
    )?;
    private_write(
        &private.join("stack.yaml"),
        include_bytes!(concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../../config/deployments/examples/blinkmorph-software.stack.yaml"
        )),
    )?;
    println!("Prepared .local/blinkmorph/stack.yaml; native capture disabled; no services started. Existing keys retained. Import the Q1 model release before stack preflight.");
    Ok(())
}
fn main() {
    if let Err(e) = run(Args::parse()) {
        eprintln!("{e}");
        std::process::exit(2)
    }
}
