use serde::{Deserialize, Serialize};

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Condition {
    pub value: bool,
    pub reason: Option<String>,
}
impl Condition {
    pub fn yes() -> Self {
        Self {
            value: true,
            reason: None,
        }
    }
    pub fn no(reason: impl Into<String>) -> Self {
        Self {
            value: false,
            reason: Some(reason.into()),
        }
    }
}

/// Independent constraints: deployment settings cannot manufacture hardware support.
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Capability {
    pub id: String,
    pub supported: Condition,
    pub qualified: Condition,
    pub enabled: Condition,
    pub available: Condition,
    pub authorized: Condition,
}
impl Capability {
    fn conditions(&self) -> [&Condition; 5] {
        [
            &self.supported,
            &self.qualified,
            &self.enabled,
            &self.available,
            &self.authorized,
        ]
    }
    pub fn effective(&self) -> bool {
        self.conditions().iter().all(|c| c.value)
    }
    pub fn reasons(&self) -> Vec<&str> {
        self.conditions()
            .into_iter()
            .filter(|c| !c.value)
            .map(|c| c.reason.as_deref().unwrap_or("unavailable"))
            .collect()
    }
}
