//! Declarative topology/profile parsing and startup environment synthesis.
//!
//! `topology.toml` describes *what* nodes exist and how they are launched;
//! `profile.toml` selects a subset and binds deployment details (CPU affinity,
//! real-time priority). The supervisor only ever sees the merged plan.

use std::collections::{BTreeMap, HashMap};
use std::path::{Path, PathBuf};
use std::time::Duration;

use anyhow::{bail, Context, Result};
use serde::Deserialize;

/// Restart policy applied by `talos up`.
#[non_exhaustive]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "kebab-case")]
pub enum RestartPolicy {
    /// Never restart the node.
    Never,
    /// Restart only after a non-zero exit or a signal.
    #[default]
    OnFailure,
    /// Always restart, regardless of the exit status.
    Always,
}

/// Scalar parameter literal supported by `topology.toml`.
#[non_exhaustive]
#[derive(Debug, Clone, Deserialize)]
#[serde(untagged)]
pub enum ParamLiteral {
    /// Boolean parameter.
    Bool(bool),
    /// Signed integer parameter.
    Int(i64),
    /// Floating-point parameter.
    Float(f64),
    /// Inline string parameter.
    String(String),
}

impl ParamLiteral {
    /// Converts the literal into the textual form expected by `TALOS_PARAM_*`.
    pub fn to_env_value(&self) -> String {
        match self {
            Self::Bool(value) => value.to_string(),
            Self::Int(value) => value.to_string(),
            Self::Float(value) => value.to_string(),
            Self::String(value) => value.clone(),
        }
    }
}

#[derive(Debug, Deserialize)]
struct TopologyFile {
    #[serde(default, rename = "node")]
    nodes: Vec<NodeSpec>,
}

#[derive(Debug, Clone, Deserialize)]
struct NodeSpec {
    name: String,
    command: Vec<String>,
    #[serde(default)]
    restart: RestartPolicy,
    #[serde(default = "default_backoff_ms")]
    backoff_ms: u64,
    #[serde(default = "default_max_backoff_ms")]
    max_backoff_ms: u64,
    #[serde(default)]
    env: BTreeMap<String, String>,
    #[serde(default)]
    remap: BTreeMap<String, String>,
    #[serde(default)]
    params: BTreeMap<String, ParamLiteral>,
    /// CPU affinity as `"4-7"`, `"0,2-3"` or `"0xF"`.
    #[serde(default)]
    cpus: Option<String>,
    /// CPU affinity as an explicit core list; equivalent to [`Self::cpus`].
    #[serde(default)]
    cpu_cores: Option<Vec<u32>>,
    #[serde(default)]
    priority: Option<i32>,
}

#[derive(Debug, Deserialize)]
struct ProfileFile {
    topology: String,
    #[serde(default)]
    only: Vec<String>,
    #[serde(default)]
    defaults: ProfileDefaults,
    /// Legacy `[[node]]` override list.
    #[serde(default, rename = "node")]
    node_list: Vec<NodeOverride>,
    /// Preferred `[nodes.<name>]` override table.
    #[serde(default)]
    nodes: BTreeMap<String, NodeOverride>,
    /// Deployment resource budgets injected into every node.
    #[serde(default)]
    resources: Resources,
}

#[derive(Debug, Default, Deserialize)]
struct ProfileDefaults {
    #[serde(default)]
    cpus: Option<String>,
    #[serde(default)]
    cpu_cores: Option<Vec<u32>>,
    #[serde(default)]
    priority: Option<i32>,
}

#[derive(Debug, Default, Deserialize)]
struct NodeOverride {
    /// Filled from the `[nodes.<name>]` key; empty in `[[node]]` form.
    #[serde(default)]
    name: String,
    #[serde(default)]
    cpus: Option<String>,
    #[serde(default)]
    cpu_cores: Option<Vec<u32>>,
    #[serde(default)]
    priority: Option<i32>,
    #[serde(default)]
    enabled: Option<bool>,
    #[serde(default)]
    env: BTreeMap<String, String>,
    #[serde(default)]
    params: BTreeMap<String, ParamLiteral>,
    /// Delay before the supervisor starts this node for the first time.
    #[serde(default)]
    startup_delay_ms: Option<u64>,
}

/// Shared-memory and port budgets applied to the whole deployment (Jetson-friendly caps).
#[derive(Debug, Default, Deserialize)]
struct Resources {
    /// Per-message shared-memory cap in MiB (`TALOS_MAX_SHM_MB`).
    #[serde(default)]
    max_shm_mb: Option<u64>,
    #[serde(default)]
    max_publishers: Option<u64>,
    #[serde(default)]
    max_subscribers: Option<u64>,
    #[serde(default)]
    max_nodes: Option<u64>,
    #[serde(default)]
    max_listeners: Option<u64>,
    #[serde(default)]
    max_notifiers: Option<u64>,
}

impl Resources {
    fn to_env(&self) -> BTreeMap<String, String> {
        let mut env = BTreeMap::new();
        let pairs = [
            ("TALOS_MAX_SHM_MB", self.max_shm_mb),
            ("TALOS_MAX_PUBLISHERS", self.max_publishers),
            ("TALOS_MAX_SUBSCRIBERS", self.max_subscribers),
            ("TALOS_MAX_NODES", self.max_nodes),
            ("TALOS_MAX_LISTENERS", self.max_listeners),
            ("TALOS_MAX_NOTIFIERS", self.max_notifiers),
        ];
        for (key, value) in pairs {
            if let Some(value) = value {
                env.insert(key.to_owned(), value.to_string());
            }
        }
        env
    }
}

/// Fully resolved launch plan for one node.
#[derive(Debug, Clone)]
pub struct NodePlan {
    /// Node name.
    pub name: String,
    /// Complete argv.
    pub command: Vec<String>,
    /// Restart policy.
    pub restart: RestartPolicy,
    /// Initial restart delay.
    pub backoff: Duration,
    /// Maximum restart delay.
    pub max_backoff: Duration,
    /// Environment injected into the child (`TALOS_*` included).
    pub env: BTreeMap<String, String>,
    /// Parsed CPU affinity mask, when configured.
    pub cpu_mask: Option<u64>,
    /// Delay before the first spawn (`startup_delay_ms`).
    pub startup_delay: Duration,
}

/// Loads a profile plus its topology and returns the merged, ordered node plans.
///
/// `only` has precedence over the profile's own subset list. An empty selection
/// means "every enabled node".
pub fn load(profile_path: &Path, only: &[String]) -> Result<Vec<NodePlan>> {
    let profile_text = std::fs::read_to_string(profile_path)
        .with_context(|| format!("unable to read profile {}", profile_path.display()))?;
    let profile: ProfileFile = toml::from_str(&profile_text)
        .with_context(|| format!("unable to parse profile {}", profile_path.display()))?;

    let topology_path = resolve_relative(profile_path, &profile.topology);
    let topology_text = std::fs::read_to_string(&topology_path)
        .with_context(|| format!("unable to read topology {}", topology_path.display()))?;
    let topology: TopologyFile = toml::from_str(&topology_text)
        .with_context(|| format!("unable to parse topology {}", topology_path.display()))?;

    let mut specs = HashMap::new();
    for spec in topology.nodes {
        if specs.insert(spec.name.clone(), spec).is_some() {
            bail!("duplicate node in topology: {}", profile.topology);
        }
    }

    let mut overrides = HashMap::new();
    for node in profile.node_list {
        if node.name.is_empty() {
            bail!(
                "[[node]] override in profile {} is missing a name",
                profile_path.display()
            );
        }
        if overrides.insert(node.name.clone(), node).is_some() {
            bail!("duplicate node override in profile: {}", profile.topology);
        }
    }
    for (name, mut node) in profile.nodes {
        node.name.clone_from(&name);
        if overrides.insert(name.clone(), node).is_some() {
            bail!("duplicate node override in profile: {name}");
        }
    }

    let requested: Vec<String> = if only.is_empty() {
        profile.only.clone()
    } else {
        only.to_vec()
    };

    let names: Vec<String> = if requested.is_empty() {
        let mut names: Vec<String> = specs
            .iter()
            .filter(|(name, _)| {
                overrides
                    .get(*name)
                    .and_then(|over| over.enabled)
                    .unwrap_or(true)
            })
            .map(|(name, _)| name.clone())
            .collect();
        names.sort();
        names
    } else {
        for name in &requested {
            if !specs.contains_key(name) {
                bail!("unknown node {name:?} requested by --only/profile");
            }
            if let Some(over) = overrides.get(name) {
                if over.enabled == Some(false) {
                    bail!("node {name:?} is disabled by the profile but was requested");
                }
            }
        }
        requested
    };

    let resource_env = profile.resources.to_env();
    let mut plans = Vec::with_capacity(names.len());
    for name in names {
        let spec = specs.remove(&name).expect("validated above");
        let over = overrides.remove(&name);
        let mut plan = build_plan(spec, over, &profile.defaults)?;
        for (key, value) in &resource_env {
            plan.env.entry(key.clone()).or_insert_with(|| value.clone());
        }
        plans.push(plan);
    }
    Ok(plans)
}

fn build_plan(
    spec: NodeSpec,
    over: Option<NodeOverride>,
    defaults: &ProfileDefaults,
) -> Result<NodePlan> {
    if spec.command.is_empty() {
        bail!("node {:?} has an empty command", spec.name);
    }

    let cpus = over
        .as_ref()
        .and_then(|value| value.cpus.clone())
        .or_else(|| defaults.cpus.clone())
        .or_else(|| spec.cpus.clone());
    let cpu_cores = over
        .as_ref()
        .and_then(|value| value.cpu_cores.clone())
        .or_else(|| defaults.cpu_cores.clone())
        .or_else(|| spec.cpu_cores.clone());
    let priority = over
        .as_ref()
        .and_then(|value| value.priority)
        .or(defaults.priority)
        .or(spec.priority);
    let startup_delay = over
        .as_ref()
        .and_then(|value| value.startup_delay_ms)
        .map(Duration::from_millis)
        .unwrap_or(Duration::ZERO);

    // Profile overrides are merged on top of the topology entry.
    let mut env = spec.env;
    if let Some(over) = &over {
        env.extend(over.env.clone());
    }
    for (logical, physical) in spec.remap {
        env.insert(format!("TALOS_REMAP_{logical}"), physical);
    }
    let mut params = spec.params;
    if let Some(over) = &over {
        params.extend(over.params.clone());
    }
    for (key, value) in params {
        env.insert(format!("TALOS_PARAM_{key}"), value.to_env_value());
    }

    let cpu_mask = match cpus {
        Some(text) if !text.trim().is_empty() => Some(parse_cpu_mask(&text)?),
        _ => match cpu_cores {
            Some(cores) => Some(mask_from_cores(&cores)?),
            None => None,
        },
    };
    if let Some(mask) = cpu_mask {
        env.insert("TALOS_CPU_MASK".to_owned(), mask.to_string());
    }
    if let Some(priority) = priority {
        env.insert("TALOS_PRIORITY".to_owned(), priority.to_string());
    }

    Ok(NodePlan {
        name: spec.name,
        command: spec.command,
        restart: spec.restart,
        backoff: Duration::from_millis(spec.backoff_ms.max(1)),
        max_backoff: Duration::from_millis(spec.max_backoff_ms.max(spec.backoff_ms.max(1))),
        env,
        cpu_mask,
        startup_delay,
    })
}

/// Converts an explicit core list (`cpu_cores = [4, 5, 6, 7]`) into the same mask as
/// `cpus = "4-7"`.
fn mask_from_cores(cores: &[u32]) -> Result<u64> {
    if cores.is_empty() {
        bail!("cpu_cores must not be empty");
    }
    let mut mask = 0u64;
    for &cpu in cores {
        set_cpu(&mut mask, cpu)?;
    }
    Ok(mask)
}

fn resolve_relative(base: &Path, path: &str) -> PathBuf {
    let candidate = PathBuf::from(path);
    if candidate.is_absolute() {
        return candidate;
    }
    base.parent()
        .unwrap_or_else(|| Path::new("."))
        .join(candidate)
}

fn default_backoff_ms() -> u64 {
    100
}

fn default_max_backoff_ms() -> u64 {
    5_000
}

/// Parses `"0-3"`, `"0,2-3"`, `"3"` or `"0xF"` into a 64-bit CPU mask.
pub fn parse_cpu_mask(text: &str) -> Result<u64> {
    let text = text.trim();
    if text.is_empty() {
        bail!("empty CPU mask");
    }
    if let Some(hex) = text.strip_prefix("0x").or_else(|| text.strip_prefix("0X")) {
        let mask = u64::from_str_radix(hex, 16).context("invalid hexadecimal CPU mask")?;
        if mask == 0 {
            bail!("CPU mask must not be zero");
        }
        return Ok(mask);
    }

    let mut mask = 0u64;
    for part in text.split(',') {
        let part = part.trim();
        if part.is_empty() {
            bail!("invalid CPU mask {text:?}");
        }
        if let Some((start, end)) = part.split_once('-') {
            let start: u32 = start.trim().parse().context("invalid CPU range")?;
            let end: u32 = end.trim().parse().context("invalid CPU range")?;
            if start > end {
                bail!("invalid descending CPU range {part:?}");
            }
            for cpu in start..=end {
                set_cpu(&mut mask, cpu)?;
            }
        } else {
            let cpu: u32 = part.parse().context("invalid CPU index")?;
            set_cpu(&mut mask, cpu)?;
        }
    }
    if mask == 0 {
        bail!("CPU mask must not be zero");
    }
    Ok(mask)
}

fn set_cpu(mask: &mut u64, cpu: u32) -> Result<()> {
    if cpu >= 64 {
        bail!("CPU index {cpu} is outside the supported 0..63 range");
    }
    *mask |= 1u64 << cpu;
    Ok(())
}

/// Parses a `TALOS_PARAM_*` literal from text.
pub fn parse_param_literal(text: &str) -> talos_abi::ParamValue {
    if text.eq_ignore_ascii_case("true") {
        return talos_abi::ParamValue::from_bool(true);
    }
    if text.eq_ignore_ascii_case("false") {
        return talos_abi::ParamValue::from_bool(false);
    }
    if let Ok(value) = text.parse::<i64>() {
        return talos_abi::ParamValue::from_i64(value);
    }
    if let Ok(value) = text.parse::<f64>() {
        return talos_abi::ParamValue::from_f64(value);
    }
    let mut bytes = [0u8; talos_abi::PARAM_BYTES_MAX];
    let len = text.len().min(talos_abi::PARAM_BYTES_MAX);
    bytes[..len].copy_from_slice(&text.as_bytes()[..len]);
    talos_abi::ParamValue::from_bytes(bytes)
}

/// Formats a parameter value for `talos ctl` output.
pub fn format_param(value: &talos_abi::ParamValue) -> String {
    if let Some(value) = value.as_bool() {
        return value.to_string();
    }
    if let Some(value) = value.as_i64() {
        return value.to_string();
    }
    if let Some(value) = value.as_f64() {
        return value.to_string();
    }
    if let Some(bytes) = value.as_bytes() {
        let len = bytes
            .iter()
            .position(|byte| *byte == 0)
            .unwrap_or(bytes.len());
        return format!("{:?}", String::from_utf8_lossy(&bytes[..len]));
    }
    "-".to_owned()
}
