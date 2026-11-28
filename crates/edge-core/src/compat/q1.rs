//! Compatibility for the existing Q1 wire ABI; not a generic robot protocol.
pub mod config;
#[cfg(feature = "q1")]
pub mod flight;
#[cfg(feature = "q1")]
pub mod hardware;
#[cfg(feature = "q1")]
pub mod ipc;
pub mod mc;
#[cfg(feature = "q1")]
pub mod policy;
#[cfg(feature = "q1")]
pub mod rotation;
#[cfg(feature = "q1")]
pub mod types;
