use serde::{Deserialize, Serialize};
use std::path::PathBuf;

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct SkillToolDef {
    pub name: String,
    pub command: Vec<String>,
    pub description: String,
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct SkillFrontmatter {
    pub name: String,
    pub description: String,
    pub robot: Option<String>,
    pub required_capabilities: Vec<String>,
    pub allowed_tools: Vec<String>,
    pub tools: Vec<SkillToolDef>,
}

#[derive(Clone, Debug, Serialize)]
pub struct LoadedSkill {
    pub meta: SkillFrontmatter,
    pub body: String,
    pub dir: PathBuf,
    pub active: bool,
    pub unmet_capabilities: Vec<String>,
}

#[derive(Clone, Debug, Serialize)]
pub struct SkillDocEntry {
    pub path: String,
    pub skill: Option<String>,
    pub kind: String,
    pub active: bool,
    pub summary: String,
    pub bytes: usize,
    pub sha256: String,
}
