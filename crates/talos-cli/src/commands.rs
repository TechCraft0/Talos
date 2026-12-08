//! Implementations of the `talos` subcommands.

use std::collections::HashMap;
use std::time::{Duration, Instant};

use anyhow::{anyhow, bail, Result};
use iceoryx2::prelude::*;
use iceoryx2::service::ipc;
use talos_abi::{ControlCommand, ControlOp, NodeState};
use talos_core::control::{ControlClient, Telemetry};
use talos_core::transport::{Qos, Subscriber};
use talos_core::wiring::ParamTable;

use crate::config::{format_param, parse_param_literal};
use crate::observe::{self, RawSubscriber};
use crate::signals;

/// `talos list`: print every live publish-subscribe topic.
pub fn list() -> Result<()> {
    let node = observe::create_node("talos-list")?;
    let topics = observe::scan_topics(&node)?;
    if topics.is_empty() {
        println!("no active publish-subscribe topics");
        return Ok(());
    }

    println!(
        "{:<34} {:<30} {:<20} {:<16} {:>4} {:>4}",
        "TOPIC", "TYPE", "TYPE_HASH", "PAYLOAD", "PUBS", "SUBS"
    );
    for topic in topics {
        let hash = topic
            .type_hash
            .map(|hash| format!("{hash:#018x}"))
            .unwrap_or_else(|| "-".to_owned());
        println!(
            "{:<34} {:<30} {:<20} {:<16} {:>4} {:>4}",
            topic.name,
            truncate(&topic.type_name, 30),
            hash,
            topic.payload_spec(),
            topic.publishers,
            topic.subscribers
        );
    }
    Ok(())
}

/// `talos hz <topic> [--latency]`: header-only rate, drop and latency statistics.
pub fn hz(topic: &str, latency: bool, duration: Option<u64>) -> Result<()> {
    let node = observe::create_node("talos-hz")?;
    let topics = observe::scan_topics(&node)?;
    let info = topics
        .into_iter()
        .find(|entry| entry.name == topic)
        .ok_or_else(|| anyhow!("topic {topic:?} is not active (try `talos list`)"))?;
    let subscriber = RawSubscriber::open_sensor(&node, topic, &info.details)?;

    signals::install()?;
    let deadline = duration.map(|seconds| Instant::now() + Duration::from_secs(seconds));
    let mut window_start = Instant::now();
    let mut received: u64 = 0;
    let mut drops: u64 = 0;
    let mut latencies: Vec<u64> = Vec::with_capacity(4096);
    let mut last_seq: HashMap<u32, u64> = HashMap::new();

    while !signals::interrupted() {
        if let Some(deadline) = deadline {
            if Instant::now() >= deadline {
                break;
            }
        }

        match subscriber.receive()? {
            Some(sample) => {
                let raw = observe::sample_bytes(&sample);
                let Some(header) = observe::read_header(raw) else {
                    continue;
                };
                if header.magic != talos_abi::MSG_MAGIC {
                    continue;
                }
                if let Some(previous) = last_seq.get(&header.pub_node_id).copied() {
                    if header.seq > previous + 1 {
                        drops += header.seq - previous - 1;
                    }
                }
                last_seq.insert(header.pub_node_id, header.seq);
                received += 1;

                if latency && header.timestamp_ns != 0 {
                    let now = observe::monotonic_ns();
                    if now >= header.timestamp_ns {
                        latencies.push(now - header.timestamp_ns);
                    }
                }
            }
            None => std::thread::sleep(Duration::from_millis(1)),
        }

        let elapsed = window_start.elapsed();
        if elapsed >= Duration::from_secs(1) {
            let seconds = elapsed.as_secs_f64();
            let rate = received as f64 / seconds;
            let lost = drops as f64 / (received + drops).max(1) as f64 * 100.0;
            if latency {
                let (p50, p99) = percentiles(&latencies);
                println!(
                    "{topic}: {rate:.1} Hz | drops: {drops} ({lost:.1}%) | latency P50={} P99={}",
                    format_ns(p50),
                    format_ns(p99)
                );
            } else {
                println!("{topic}: {rate:.1} Hz | drops: {drops} ({lost:.1}%)");
            }
            received = 0;
            drops = 0;
            latencies.clear();
            window_start = Instant::now();
        }
    }
    Ok(())
}

/// `talos top`: aggregate 1 Hz telemetry heartbeats.
pub fn top(duration: Option<u64>) -> Result<()> {
    let node = observe::create_node("talos-top")?;
    let subscriber = Subscriber::<Telemetry>::create(&node, "/_talos/telemetry", Qos::State)?;
    signals::install()?;
    let deadline = duration.map(|seconds| Instant::now() + Duration::from_secs(seconds));

    let mut telemetry: HashMap<u32, Telemetry> = HashMap::new();
    let mut last_print = Instant::now();
    println!(
        "{:<12} {:<8} {:<12} {:>10} {:>10} {:>10} {:>10}",
        "NODE_ID", "PID", "STATE", "LOOPS", "P50(us)", "P99(us)", "RSS(KB)"
    );

    while !signals::interrupted() {
        if let Some(deadline) = deadline {
            if Instant::now() >= deadline {
                break;
            }
        }
        while let Some(sample) = subscriber.receive()? {
            let heartbeat = sample.0;
            telemetry.insert(heartbeat.node_id as u32, heartbeat);
        }
        if last_print.elapsed() >= Duration::from_secs(1) {
            let mut entries: Vec<&Telemetry> = telemetry.values().collect();
            entries.sort_by_key(|entry| entry.pid);
            for entry in entries {
                println!(
                    "{:<12} {:<8} {:<12} {:>10} {:>10.1} {:>10.1} {:>10}",
                    format!("{:#x}", entry.node_id),
                    entry.pid,
                    format_state(entry.state),
                    entry.loop_count,
                    entry.p50_cycle_ns as f64 / 1000.0,
                    entry.p99_cycle_ns as f64 / 1000.0,
                    rss_kb(entry.pid)
                        .map(|value| value.to_string())
                        .unwrap_or_else(|| "-".to_owned())
                );
            }
            last_print = Instant::now();
        }
        std::thread::sleep(Duration::from_millis(5));
    }
    Ok(())
}

/// `talos ctl <node> <pause|resume|bypass|set k=v>`.
pub fn ctl(node_name: &str, action: &str, value: Option<&str>) -> Result<()> {
    let node = observe::create_node("talos-ctl")?;
    let topic = format!("/_talos/ctl/{node_name}");
    let service_name = ServiceName::new(&topic).map_err(|_| anyhow!("invalid node name"))?;
    let exists = ipc::Service::does_exist(
        &service_name,
        Config::global_config(),
        MessagingPattern::RequestResponse,
    )
    .map_err(|error| anyhow!("unable to query control service: {error:?}"))?;
    if !exists {
        bail!("node {node_name:?} is not running (no {topic} service)");
    }

    let request_id = observe::monotonic_ns();
    let command = match action {
        "pause" => ControlCommand::new(ControlOp::Pause, request_id),
        "resume" => ControlCommand::new(ControlOp::Resume, request_id),
        "bypass" => ControlCommand::new(ControlOp::Bypass, request_id),
        "set" => {
            let spec = value.ok_or_else(|| anyhow!("`set` requires a key=value argument"))?;
            let (key, literal) = spec
                .split_once('=')
                .ok_or_else(|| anyhow!("`set` expects key=value, got {spec:?}"))?;
            let mut command = ControlCommand::new(ControlOp::SetParam, request_id);
            command.param_id = ParamTable::id(key.trim());
            command.value = parse_param_literal(literal.trim());
            command
        }
        other => bail!("unknown control action {other:?} (pause|resume|bypass|set)"),
    };

    let mut client = ControlClient::create(&node, node_name)?;
    let response = client.send(command)?;
    println!(
        "node={node_name} state={:?} error={} request_id={}",
        response.state, response.error, response.request_id
    );
    if matches!(command.op, ControlOp::SetParam) {
        println!("value={}", format_param(&response.value));
    }
    if response.error != 0 {
        bail!("control command failed with error code {}", response.error);
    }
    Ok(())
}

fn truncate(text: &str, width: usize) -> String {
    if text.len() <= width {
        return text.to_owned();
    }
    let mut truncated = text[..width.saturating_sub(1)].to_owned();
    truncated.push('…');
    truncated
}

fn format_state(state: NodeState) -> &'static str {
    match state {
        NodeState::Initializing => "init",
        NodeState::Running => "running",
        NodeState::Paused => "paused",
        NodeState::Bypass => "bypass",
    }
}

fn percentiles(samples: &[u64]) -> (u64, u64) {
    if samples.is_empty() {
        return (0, 0);
    }
    let mut sorted = samples.to_vec();
    sorted.sort_unstable();
    let index = |percent: usize| sorted[(sorted.len() - 1) * percent / 100];
    (index(50), index(99))
}

fn format_ns(value: u64) -> String {
    if value >= 1_000_000 {
        format!("{:.2}ms", value as f64 / 1_000_000.0)
    } else if value >= 1_000 {
        format!("{:.1}us", value as f64 / 1_000.0)
    } else {
        format!("{value}ns")
    }
}

fn rss_kb(pid: u32) -> Option<u64> {
    let statm = std::fs::read_to_string(format!("/proc/{pid}/statm")).ok()?;
    let pages: u64 = statm.split_whitespace().nth(1)?.parse().ok()?;
    // SAFETY: `_SC_PAGESIZE` is a valid constant; `sysconf` has no preconditions.
    let page_size = unsafe { libc::sysconf(libc::_SC_PAGESIZE) };
    if page_size <= 0 {
        return None;
    }
    Some(pages * page_size as u64 / 1024)
}
