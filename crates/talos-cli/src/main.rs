//! Talos command-line operations tool.
//!
//! Subcommands:
//! * `launch <config>` - start all nodes from a TOML file and multiplex their output.
//! * `list`            - list the currently active iceoryx2 services.
//! * `hz <topic>`      - subscribe to a topic and report its rate, jitter and latency.

mod hz;
mod launch;
mod list;

use std::process::ExitCode;

use anyhow::{bail, Result};

const USAGE: &str = "\
Talos v0.3 - real-time zero-copy robot communication

Usage:
  talos launch <config.toml>          start every node described by the config
  talos list [--all]                  list active iceoryx2 services
  talos hz <topic> [--type <TYPE>] [--latency]
                                      measure rate, jitter and end-to-end latency
  talos help                          show this help

hz types:
  imu        talos_msgs/ImuMsg          (auto-detected when omitted)
  image      talos_msgs/Image640x480
  image2448  talos_msgs/Image2448x2048
  lidar      talos_msgs/PointCloud24k
  lidar64    talos_msgs/PointCloud64k
  bboxes     talos_msgs/BBox3DArray128
  tracks     talos_msgs/TrackedObjectArray128
  bboxes2d   talos_msgs/BBox2DArray128
  twist      talos_msgs/TwistCmd";

fn main() -> ExitCode {
    match run() {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("talos: {error:#}");
            ExitCode::FAILURE
        }
    }
}

fn run() -> Result<()> {
    let mut args = std::env::args().skip(1);
    let Some(command) = args.next() else {
        println!("{USAGE}");
        return Ok(());
    };

    match command.as_str() {
        "launch" => {
            let Some(config) = args.next() else {
                bail!("`talos launch` requires a config path\n\n{USAGE}");
            };
            if args.next().is_some() {
                bail!("unexpected argument after `talos launch {config}`");
            }
            launch::run(&config)
        }
        "list" => {
            let mut all = false;
            for arg in args {
                match arg.as_str() {
                    "--all" | "-a" => all = true,
                    other => bail!("unexpected argument `{other}` for `talos list`"),
                }
            }
            list::run(all)
        }
        "hz" => {
            let Some(topic) = args.next() else {
                bail!("`talos hz` requires a topic\n\n{USAGE}");
            };
            let mut kind: Option<String> = None;
            let mut latency = false;
            while let Some(arg) = args.next() {
                if arg == "--latency" || arg == "-l" {
                    latency = true;
                } else if arg == "--type" || arg == "-t" {
                    let Some(value) = args.next() else {
                        bail!("`--type` requires one of: imu, image, image2448, lidar, lidar64, bboxes, tracks, bboxes2d, twist");
                    };
                    kind = Some(value);
                } else if let Some(value) = arg.strip_prefix("--type=") {
                    kind = Some(value.to_owned());
                } else {
                    bail!("unexpected argument `{arg}` for `talos hz`");
                }
            }
            hz::run(&topic, kind.as_deref(), latency)
        }
        "help" | "-h" | "--help" => {
            println!("{USAGE}");
            Ok(())
        }
        other => bail!("unknown command `{other}`\n\n{USAGE}"),
    }
}
