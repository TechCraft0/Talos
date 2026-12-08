//! Node context primitives: iceoryx2 node hosting, CPU affinity and scheduling policy.
//!
//! `SIGINT`/`SIGTERM` handling is provided by the `WaitSet` in [`crate::executor`]; the
//! iceoryx2 `Node` and all ports are owned by the node context and dropped deterministically
//! when the executor returns.

use std::io;

use iceoryx2::prelude::*;
use iceoryx2::service::ipc;

use crate::error::{Error, Result};

/// Raw node context shared by all runtime modules.
pub struct Context {
    node: iceoryx2::node::Node<ipc::Service>,
    name: String,
    node_id: u32,
}

impl Context {
    /// Creates the iceoryx2 node and applies optional CPU affinity / scheduling settings.
    pub fn create(name: &str) -> Result<Self> {
        let node_name = NodeName::new(name).map_err(|_| Error::InvalidName(name.to_owned()))?;
        let node = NodeBuilder::new()
            .name(&node_name)
            .create::<ipc::Service>()
            .map_err(|error| Error::Ipc(error.to_string()))?;
        let context = Self {
            node,
            name: name.to_owned(),
            node_id: crate::wiring::ParamTable::id(name),
        };
        context.apply_from_env()?;
        Ok(context)
    }

    /// Returns the underlying iceoryx2 node.
    pub fn node(&self) -> &iceoryx2::node::Node<ipc::Service> {
        &self.node
    }

    /// Returns the node name.
    pub fn name(&self) -> &str {
        &self.name
    }

    /// Returns the stable 32-bit node id written into `MsgHeader::pub_node_id`.
    pub fn node_id(&self) -> u32 {
        self.node_id
    }

    fn apply_from_env(&self) -> Result<()> {
        if let Ok(mask) = std::env::var("TALOS_CPU_MASK") {
            if let Ok(mask) = mask.parse::<u64>() {
                set_cpu_affinity(mask)?;
            }
        }
        if let Ok(priority) = std::env::var("TALOS_PRIORITY") {
            if let Ok(priority) = priority.parse::<i32>() {
                set_realtime_priority(priority)?;
            }
        }
        Ok(())
    }
}

/// Pins the current thread to the CPUs selected by `mask`.
pub fn set_cpu_affinity(mask: u64) -> Result<()> {
    if mask == 0 {
        return Err(Error::InvalidName("empty CPU mask".to_owned()));
    }
    // SAFETY: `cpu_set_t` is a plain bitset; CPU_ZERO/CPU_SET initialize it completely.
    unsafe {
        let mut set: libc::cpu_set_t = core::mem::zeroed();
        libc::CPU_ZERO(&mut set);
        for cpu in 0..64 {
            if mask & (1u64 << cpu) != 0 {
                libc::CPU_SET(cpu, &mut set);
            }
        }
        if libc::sched_setaffinity(0, core::mem::size_of::<libc::cpu_set_t>(), &set) != 0 {
            return Err(Error::Ipc(format!(
                "sched_setaffinity: {}",
                io::Error::last_os_error()
            )));
        }
    }
    Ok(())
}

/// Sets the current thread to `SCHED_FIFO` with the given static priority.
pub fn set_realtime_priority(priority: i32) -> Result<()> {
    if priority <= 0 {
        return Err(Error::Ipc("priority must be positive".to_owned()));
    }
    let parameters = libc::sched_param {
        sched_priority: priority,
    };
    // SAFETY: `parameters` is a valid `sched_param` for the duration of the call.
    let result = unsafe { libc::sched_setscheduler(0, libc::SCHED_FIFO, &parameters) };
    if result != 0 {
        return Err(Error::Ipc(format!(
            "sched_setscheduler: {}",
            io::Error::last_os_error()
        )));
    }
    Ok(())
}
