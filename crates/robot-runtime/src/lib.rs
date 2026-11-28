pub mod adapters;

pub mod blinkmorph_execution;

#[cfg(feature = "execution-v3")]
pub mod execution_v3;
#[cfg(any(feature = "execution-v3", feature = "supermimic"))]
pub mod sdk_ownership;

#[cfg(feature = "execution-v3")]
pub use adapters::q1::execution_v3 as execution_v3_q1;

pub use adapters::q1::sdk_source as q1_sdk_source;

#[cfg(feature = "execution-v3")]
pub use adapters::q1::sdk_entry as q1_sdk_entry;

pub mod telemetry;
