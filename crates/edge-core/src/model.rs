use serde::{Deserialize, Serialize};

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct TensorSpec {
    pub name: String,
    pub dtype: String,
    pub shape: Vec<i64>,
}

/// Only the tensor ABI. Observation/action semantics stay in the algorithm adapter.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ModelInterface {
    pub inputs: Vec<TensorSpec>,
    pub outputs: Vec<TensorSpec>,
}
impl ModelInterface {
    pub fn validate(&self, actual: &Self) -> Result<(), String> {
        if self != actual {
            return Err(format!(
                "model tensor ABI mismatch: expected {self:?}, actual {actual:?}"
            ));
        }
        Ok(())
    }
}
