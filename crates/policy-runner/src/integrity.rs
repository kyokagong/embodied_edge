//! Model artifact integrity helpers shared by supported model adapters.
use sha2::{Digest, Sha256};
use std::path::{Path, PathBuf};
pub fn hash(path: &Path) -> Result<String, String> {
    use std::io::Read;
    let mut f = std::fs::File::open(path).map_err(|e| e.to_string())?;
    let mut h = Sha256::new();
    let mut b = [0; 65536];
    loop {
        let n = f.read(&mut b).map_err(|e| e.to_string())?;
        if n == 0 {
            break;
        }
        h.update(&b[..n]);
    }
    Ok(format!("{:x}", h.finalize()))
}
pub fn contained(root: &Path, name: &str) -> Result<PathBuf, String> {
    let p = root.join(name).canonicalize().map_err(|e| e.to_string())?;
    if !p.starts_with(root) {
        return Err("Artifact path escapes release".into());
    }
    Ok(p)
}
