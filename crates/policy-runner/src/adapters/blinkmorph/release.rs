//! Content-addressed, idempotent Q1 release import. Never changes a model in place.
use super::package::{Package, PackageTrust};
use serde::{Deserialize, Serialize};
use std::{
    collections::BTreeMap,
    io::{Read, Write},
    path::{Component, Path, PathBuf},
};
#[derive(Clone, Debug, Serialize, Deserialize, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
pub struct Manifest {
    pub schema: String,
    pub release_id: String,
    pub family: String,
    pub robot: String,
    pub adapter_revision: u32,
    pub source_manifest_sha256: String,
    pub model_sha256: String,
    pub metadata_sha256: String,
    pub files: BTreeMap<String, String>,
    pub hardware_qualified: bool,
}
pub fn identity(p: &Package) -> String {
    if p.is_compact() {
        let iter = p.metadata["iteration"].as_u64().unwrap_or(12000);
        let sha = p
            .compact_source_manifest_sha()
            .unwrap_or(super::compact::SOURCE_MANIFEST);
        return format!("q1-mimic-{iter}-{}", &sha[..16]);
    }
    format!(
        "{}-blinkmorph-{}-{}",
        p.robot,
        p.metadata["iteration"],
        &p.source_manifest_sha[..16]
    )
}
fn entries(p: &Package) -> Result<BTreeMap<String, String>, String> {
    let text = std::fs::read_to_string(p.root.join("SHA256SUMS_ALL")).map_err(|e| e.to_string())?;
    let mut files = BTreeMap::new();
    for line in text.lines() {
        let (sha, name) = line.split_once(' ').ok_or("Malformed source digest")?;
        let name = name.trim().trim_start_matches("./");
        if Path::new(name)
            .components()
            .any(|c| !matches!(c, Component::Normal(_)))
            || sha.len() != 64
            || !sha.bytes().all(|c| c.is_ascii_hexdigit())
            || files.insert(name.into(), sha.into()).is_some()
        {
            return Err("Invalid source manifest entry".into());
        }
    }
    files.insert("SHA256SUMS_ALL".into(), p.source_manifest_sha.clone());
    Ok(files)
}
pub fn open(root: &Path) -> Result<Manifest, String> {
    open_checked(root, None)
}
/// Explicit content pins do not grant hardware qualification; release.json must still deny it.
pub fn open_pinned(root: &Path, trust: &PackageTrust) -> Result<Manifest, String> {
    trust.validate()?;
    open_checked(root, Some(trust))
}
fn open_checked(root: &Path, trust: Option<&PackageTrust>) -> Result<Manifest, String> {
    let f = std::fs::File::open(root.join("release.json")).map_err(|e| e.to_string())?;
    let mut bytes = vec![];
    f.take(1_048_577)
        .read_to_end(&mut bytes)
        .map_err(|e| e.to_string())?;
    if bytes.len() > 1_048_576 {
        return Err("Release manifest too large".into());
    }
    let m: Manifest = serde_json::from_slice(&bytes).map_err(|e| e.to_string())?;
    if m.schema != "embodied.policy.release/v1"
        || !((m.family=="blinkmorph" && m.adapter_revision==1) || (m.family=="mimic" && m.adapter_revision==2))
        || m.robot != "q1"
        || m.hardware_qualified
    {
        return Err("Unapproved release identity".into());
    }
    let bundle = root
        .join("bundle")
        .canonicalize()
        .map_err(|e| e.to_string())?;
    let p = match trust {
        Some(trust) => Package::load_pinned(&bundle, "q1", trust)?,
        None => Package::load(&bundle, "q1")?,
    };
    if (m.family=="mimic") != p.is_compact() || m.release_id != identity(&p)
        || m.source_manifest_sha256 != p.source_manifest_sha
        || m.model_sha256 != p.model_sha
        || m.metadata_sha256 != p.json_sha
        || m.files != entries(&p)?
    {
        return Err("Release differs from approved bundle".into());
    }
    Ok(m)
}
pub fn import(source: &Path, destination: &Path) -> Result<Manifest, String> {
    let p = Package::load(source, "q1")?;
    let m = Manifest {
        schema: "embodied.policy.release/v1".into(),
        release_id: identity(&p),
        family: "blinkmorph".into(),
        robot: "q1".into(),
        adapter_revision: 1,
        source_manifest_sha256: p.source_manifest_sha.clone(),
        model_sha256: p.model_sha.clone(),
        metadata_sha256: p.json_sha.clone(),
        files: entries(&p)?,
        hardware_qualified: false,
    };
    std::fs::create_dir_all(destination).map_err(|e| e.to_string())?;
    let final_path = destination.join(&m.release_id);
    if final_path.exists() {
        let old = open(&final_path)?;
        if old != m {
            return Err("Existing release identity collision".into());
        }
        return Ok(old);
    }
    let scratch: PathBuf = destination.join(format!(
        ".import-{}-{}",
        std::process::id(),
        rand::random::<u64>()
    ));
    std::fs::create_dir(&scratch).map_err(|e| e.to_string())?;
    let result = (|| {
        let bundle = scratch.join("bundle");
        std::fs::create_dir(&bundle).map_err(|e| e.to_string())?;
        for (name, sha) in &m.files {
            let from = crate::integrity::contained(&p.root, name)?;
            let to = bundle.join(name);
            if let Some(parent) = to.parent() {
                std::fs::create_dir_all(parent).map_err(|e| e.to_string())?;
            }
            let mut input = std::fs::File::open(from).map_err(|e| e.to_string())?;
            let mut output = std::fs::OpenOptions::new()
                .write(true)
                .create_new(true)
                .open(&to)
                .map_err(|e| e.to_string())?;
            std::io::copy(&mut input, &mut output).map_err(|e| e.to_string())?;
            output.sync_all().map_err(|e| e.to_string())?;
            if crate::integrity::hash(&to)? != *sha {
                return Err(format!("Import source changed: {name}"));
            }
            #[cfg(unix)]
            {
                use std::os::unix::fs::PermissionsExt;
                std::fs::set_permissions(&to, std::fs::Permissions::from_mode(0o444))
                    .map_err(|e| e.to_string())?;
            }
        }
        let mut file = std::fs::OpenOptions::new()
            .write(true)
            .create_new(true)
            .open(scratch.join("release.json"))
            .map_err(|e| e.to_string())?;
        file.write_all(&serde_json::to_vec_pretty(&m).map_err(|e| e.to_string())?)
            .map_err(|e| e.to_string())?;
        file.sync_all().map_err(|e| e.to_string())?;
        open(&scratch)?;
        // Serialize importer publication so a concurrent import cannot replace an existing directory.
        let lock = destination.join(".import.lock");
        let _guard = ImportLock::acquire(&lock)?;
        if final_path.exists() {
            let old = open(&final_path)?;
            if old != m {
                return Err("Concurrent release conflict".into());
            }
            std::fs::remove_dir_all(&scratch).map_err(|e| e.to_string())?;
        } else {
            std::fs::rename(&scratch, &final_path).map_err(|e| e.to_string())?;
        }
        Ok(m)
    })();
    if result.is_err() {
        let _ = std::fs::remove_dir_all(&scratch);
    }
    result
}
struct ImportLock(std::fs::File);
impl ImportLock {
    fn acquire(path: &Path) -> Result<Self, String> {
        use std::os::{fd::AsRawFd, unix::fs::OpenOptionsExt};
        let file = std::fs::OpenOptions::new()
            .read(true)
            .write(true)
            .create(true)
            .truncate(false)
            .mode(0o600)
            .custom_flags(libc::O_NOFOLLOW | libc::O_CLOEXEC)
            .open(path)
            .map_err(|e| e.to_string())?;
        if unsafe { libc::flock(file.as_raw_fd(), libc::LOCK_EX | libc::LOCK_NB) } != 0 {
            return Err("Import publication busy".into());
        }
        Ok(Self(file))
    }
}
impl Drop for ImportLock {
    fn drop(&mut self) {
        use std::os::fd::AsRawFd;
        unsafe {
            libc::flock(self.0.as_raw_fd(), libc::LOCK_UN);
        }
    }
}
