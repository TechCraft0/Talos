//! `talos`: single static binary for orchestration and type-driven diagnostics.

use std::path::PathBuf;

use clap::{Parser, Subcommand};
use talos_cli::{commands, mcap_io, supervisor};

#[derive(Parser)]
#[command(
    name = "talos",
    version,
    about = "Talos v0.1 runtime: supervisor, type-agnostic diagnostics and schema-less MCAP"
)]
struct Cli {
    #[command(subcommand)]
    command: Command,
}

#[derive(Subcommand)]
enum Command {
    /// Supervise every node described by a profile.
    Up {
        /// Profile file (references its topology file).
        profile: PathBuf,
        /// Start only this comma-separated subset of nodes.
        #[arg(long, value_delimiter = ',', value_name = "NODE")]
        only: Vec<String>,
    },
    /// List active topics, type hashes and payload specifications.
    List,
    /// Measure frame rate, drop rate and (optionally) IPC latency.
    Hz {
        /// Topic name, e.g. `/cam_front/image`.
        topic: String,
        /// Include P50/P99 end-to-end IPC latency from `MsgHeader::timestamp_ns`.
        #[arg(long)]
        latency: bool,
        /// Stop after this many seconds instead of waiting for Ctrl-C.
        #[arg(long, value_name = "SECONDS")]
        duration: Option<u64>,
    },
    /// Aggregate 1 Hz node telemetry (state, WaitSet cycle cost, RSS).
    Top {
        /// Stop after this many seconds instead of waiting for Ctrl-C.
        #[arg(long, value_name = "SECONDS")]
        duration: Option<u64>,
    },
    /// Send a millisecond-level control command to a node.
    Ctl {
        /// Target node name.
        node: String,
        /// `pause`, `resume`, `bypass` or `set`.
        action: String,
        /// `key=value` for `set`.
        value: Option<String>,
    },
    /// Record raw ABI samples into a schema-less MCAP container.
    Record {
        /// Comma-separated topics to record.
        #[arg(long, value_delimiter = ',', required = true, value_name = "TOPIC")]
        topic: Vec<String>,
        /// Output MCAP file.
        #[arg(short, long)]
        output: PathBuf,
        /// Stop after this many seconds instead of waiting for Ctrl-C.
        #[arg(long, value_name = "SECONDS")]
        duration: Option<u64>,
        /// MCAP chunk compression (`none` or `zstd`).
        #[arg(long, value_enum, default_value_t = mcap_io::RecordCompression::None)]
        compress: mcap_io::RecordCompression,
        /// Embed config or calibration files as MCAP attachments (repeatable).
        #[arg(long, value_name = "FILE")]
        attach: Vec<PathBuf>,
    },
    /// Replay an MCAP file at its original timestamp cadence.
    Play {
        /// MCAP file produced by `talos record`.
        file: PathBuf,
        /// Playback speed multiplier.
        #[arg(long, default_value_t = 1.0)]
        rate: f64,
    },
}

fn main() -> anyhow::Result<()> {
    match Cli::parse().command {
        Command::Up { profile, only } => supervisor::run(&profile, &only),
        Command::List => commands::list(),
        Command::Hz {
            topic,
            latency,
            duration,
        } => commands::hz(&topic, latency, duration),
        Command::Top { duration } => commands::top(duration),
        Command::Ctl {
            node,
            action,
            value,
        } => commands::ctl(&node, &action, value.as_deref()),
        Command::Record {
            topic,
            output,
            duration,
            compress,
            attach,
        } => mcap_io::record_with_options(
            &topic,
            &output,
            duration,
            &mcap_io::RecordOptions {
                compression: compress,
                attachments: attach,
            },
        ),
        Command::Play { file, rate } => mcap_io::play(&file, rate),
    }
}
