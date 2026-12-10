//! Talos L1 core runtime.
//!
//! The runtime is intentionally thin: iceoryx2 provides shared-memory transport, while this
//! crate contributes the Talos ABI header stamping, QoS presets, the single-threaded
//! event loop, the four-state lifecycle, startup remapping/parameters and the lock-free
//! control plane.
//!
//! It must never depend on `talos-msgs`, `tokio`, network stacks or TOML/serde.

#![deny(missing_docs)]
#![deny(unsafe_op_in_unsafe_fn)]
#![deny(clippy::undocumented_unsafe_blocks)]

pub mod context;
pub mod control;
pub mod error;
pub mod executor;
pub mod raw;
pub mod transport;
pub mod wiring;

pub use error::{Error, Result};
pub use executor::{Execution, Executor, Node};
pub use transport::Qos;
