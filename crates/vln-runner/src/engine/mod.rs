//! Inference engine abstraction (`VlnEngine`), Mock backend, and APXinf CUDA LightNav-0.5 backend.

pub mod mock;

#[cfg(feature = "apxinf-cuda")]
pub mod apxinf_lightnav;

use edge_core::vln::{VlnEmbodimentSpec, VlnStepMeta, VlnStepResponse};

#[derive(Clone, Debug)]
pub struct EngineInfo {
    pub backend: String,
    pub model_id: String,
    pub quant_mode: String,
    pub model_loaded: bool,
}

/// Thread-safe backend interface for `vln-runner`.
pub trait VlnEngine: Send + Sync {
    fn info(&self) -> EngineInfo;

    fn create_session(
        &self,
        session_id: &str,
        generation: u64,
        instruction: &str,
        embodiment: Option<&VlnEmbodimentSpec>,
    ) -> Result<(), String>;

    fn drop_session(&self, session_id: &str) -> Result<(), String>;

    fn infer_step(&self, meta: &VlnStepMeta, image_bytes: &[u8]) -> VlnStepResponse;

    fn dropped_frames(&self) -> u64 {
        0
    }
}
