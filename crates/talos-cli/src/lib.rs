//! Talos L2 orchestration and diagnostics library.
//!
//! The `talos` binary is a thin wrapper around this crate: everything here is
//! intentionally type-agnostic and never depends on `talos-msgs`.

pub mod commands;
pub mod config;
pub mod mcap_io;
pub mod observe;
pub mod shm;
pub mod signals;
pub mod supervisor;
