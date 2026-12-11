//! Node context primitives: iceoryx2 node hosting, CPU affinity and scheduling policy.
//!
//! `SIGINT`/`SIGTERM` handling is provided by the `WaitSet` in [`crate::executor`]; the
//! iceoryx2 `Node` and all ports are owned by the node context and dropped deterministically
//! when the executor returns.

use std::io;

use iceoryx2::prelude::*;
use iceoryx2::service::ipc;

use crate::error::{Error, Result};

/// Default publisher limit applied when no `iceoryx2` configuration file is supplied.
pub const DEFAULT_MAX_PUBLISHERS: usize = 64;
/// Default subscriber limit applied when no `iceoryx2` configuration file is supplied.
pub const DEFAULT_MAX_SUBSCRIBERS: usize = 64;
/// Default node limit applied when no `iceoryx2` configuration file is supplied.
pub const DEFAULT_MAX_NODES: usize = 128;
/// Default listener limit applied when no `iceoryx2` configuration file is supplied.
pub const DEFAULT_MAX_LISTENERS: usize = 64;
/// Default notifier limit applied when no `iceoryx2` configuration file is supplied.
pub const DEFAULT_MAX_NOTIFIERS: usize = 64;

/// Raw node context shared by all runtime modules.
pub struct Context {
    node: iceoryx2::node::Node<ipc::Service>,
    name: String,
    node_id: u32,
}

impl Context {
    /// Creates the iceoryx2 node and applies optional CPU affinity / scheduling settings.
    ///
    /// The node uses Talos' raised service limits unless `TALOS_IOX2_CONFIG` points at an
    /// explicit `iceoryx2` configuration file; `TALOS_MAX_*` variables always win so the
    /// supervisor can inject per-deployment `[resources]` budgets.
    pub fn create(name: &str) -> Result<Self> {
        let node_name = NodeName::new(name).map_err(|_| Error::InvalidName(name.to_owned()))?;
        let config = io_config()?;
        let node = NodeBuilder::new()
            .name(&node_name)
            .config(&config)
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

/// Builds the iceoryx2 configuration used by every Talos node.
fn io_config() -> Result<Config> {
    let custom_file = std::env::var("TALOS_IOX2_CONFIG")
        .ok()
        .map(|path| path.trim().to_owned())
        .filter(|path| !path.is_empty());
    let mut config = match custom_file {
        Some(path) => {
            let file = FilePath::try_from(path.as_str())
                .map_err(|error| Error::Ipc(format!("TALOS_IOX2_CONFIG {path:?}: {error:?}")))?;
            Config::from_file(&file)
                .map_err(|error| Error::Ipc(format!("TALOS_IOX2_CONFIG {path:?}: {error:?}")))?
        }
        None => {
            let mut config = Config::default();
            apply_default_limits(&mut config);
            config
        }
    };
    apply_env_limits(&mut config)?;
    Ok(config)
}

fn apply_default_limits(config: &mut Config) {
    let publish_subscribe = &mut config.defaults.publish_subscribe;
    publish_subscribe.max_publishers = DEFAULT_MAX_PUBLISHERS;
    publish_subscribe.max_subscribers = DEFAULT_MAX_SUBSCRIBERS;
    publish_subscribe.max_nodes = DEFAULT_MAX_NODES;
    let event = &mut config.defaults.event;
    event.max_listeners = DEFAULT_MAX_LISTENERS;
    event.max_notifiers = DEFAULT_MAX_NOTIFIERS;
    event.max_nodes = DEFAULT_MAX_NODES;
}

fn apply_env_limits(config: &mut Config) -> Result<()> {
    if let Some(value) = env_limit("TALOS_MAX_PUBLISHERS")? {
        config.defaults.publish_subscribe.max_publishers = value;
    }
    if let Some(value) = env_limit("TALOS_MAX_SUBSCRIBERS")? {
        config.defaults.publish_subscribe.max_subscribers = value;
    }
    if let Some(value) = env_limit("TALOS_MAX_NODES")? {
        config.defaults.publish_subscribe.max_nodes = value;
        config.defaults.event.max_nodes = value;
    }
    if let Some(value) = env_limit("TALOS_MAX_LISTENERS")? {
        config.defaults.event.max_listeners = value;
    }
    if let Some(value) = env_limit("TALOS_MAX_NOTIFIERS")? {
        config.defaults.event.max_notifiers = value;
    }
    Ok(())
}

fn env_limit(name: &str) -> Result<Option<usize>> {
    match std::env::var(name) {
        Ok(text) if !text.trim().is_empty() => match text.trim().parse::<usize>() {
            Ok(value) if value > 0 => Ok(Some(value)),
            _ => Err(Error::InvalidName(format!(
                "{name} must be a positive integer, got {text:?}"
            ))),
        },
        _ => Ok(None),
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
