//! Simulated algorithm node.
//!
//! Subscribes to the IMU and camera streams, measures end-to-end latency from the
//! publisher's system-wide `CLOCK_MONOTONIC` timestamp, prints P50/P99/Max every 100
//! frames, and publishes a `TwistCmd` on `/cmd/vel` for every IMU sample.
//!
//! The latency window is a fixed `[u64; 100]` sorted in place: the receive path performs no
//! heap allocation.

use std::cell::RefCell;
use std::rc::Rc;
use std::time::Duration;

use talos_core::{Node, Publisher, Qos};
use talos_msgs::{Image640x480, ImuMsg, MsgHeader, TwistCmd};

const IMU_TOPIC: &str = "/sensor/imu";
const CAMERA_TOPIC: &str = "/sensor/cam_front";
const CMD_TOPIC: &str = "/cmd/vel";
const WINDOW: usize = 100;
const GLOBAL_CAP: usize = 20_000;
const USAGE: &str = "\
Usage: algo_sim [--slow-ms <N>]

Options:
  --slow-ms <N>  Block the camera callback for N milliseconds (default: 0)
  -h, --help     Print this help";

/// Nanoseconds on the system-wide monotonic clock (`CLOCK_MONOTONIC`).
fn monotonic_now_ns() -> u64 {
    let mut ts = libc::timespec {
        tv_sec: 0,
        tv_nsec: 0,
    };
    // SAFETY: `ts` is a valid, writable `timespec`; `CLOCK_MONOTONIC` is always supported
    // on Linux and `clock_gettime` does not retain the pointer.
    let rc = unsafe { libc::clock_gettime(libc::CLOCK_MONOTONIC, &mut ts) };
    assert_eq!(rc, 0, "clock_gettime(CLOCK_MONOTONIC) failed");
    (ts.tv_sec as u64) * 1_000_000_000 + ts.tv_nsec as u64
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
struct Options {
    slow_ms: u64,
}

/// Parses arguments. `Ok(None)` means `--help` was requested.
fn parse_options(args: impl Iterator<Item = String>) -> Result<Option<Options>, String> {
    let mut options = Options::default();
    let mut args = args;

    while let Some(arg) = args.next() {
        if arg == "--slow-ms" {
            let value = args
                .next()
                .ok_or_else(|| "--slow-ms requires a value".to_owned())?;
            options.slow_ms = value
                .parse()
                .map_err(|_| format!("invalid --slow-ms value '{value}'"))?;
        } else if let Some(value) = arg.strip_prefix("--slow-ms=") {
            options.slow_ms = value
                .parse()
                .map_err(|_| format!("invalid --slow-ms value '{value}'"))?;
        } else if arg == "-h" || arg == "--help" {
            return Ok(None);
        } else {
            return Err(format!("unexpected argument '{arg}'"));
        }
    }

    Ok(Some(options))
}

fn main() -> talos_core::Result<()> {
    let options = match parse_options(std::env::args().skip(1)) {
        Ok(Some(options)) => options,
        Ok(None) => {
            println!("{USAGE}");
            return Ok(());
        }
        Err(message) => {
            eprintln!("algo_sim: {message}\n\n{USAGE}");
            std::process::exit(2);
        }
    };

    let mut node = Node::new("algo_sim")?;
    let cmd_publisher = node.create_publisher::<TwistCmd>(CMD_TOPIC, Qos::Reliable)?;

    let imu_global = Rc::new(RefCell::new(GlobalLatency::new()));
    let image_global = Rc::new(RefCell::new(GlobalLatency::new()));

    let mut imu_stats = LatencyWindow::new("imu");
    let imu_global_cb = Rc::clone(&imu_global);
    let mut cmd_seq = 0u64;
    node.create_subscriber::<ImuMsg, _>(IMU_TOPIC, Qos::Sensor, move |msg| {
        let now_ns = monotonic_now_ns();
        let latency_ns = now_ns.saturating_sub(msg.header.timestamp_ns);
        imu_stats.record(msg.header.seq, latency_ns);
        imu_global_cb.borrow_mut().record(latency_ns);
        cmd_seq += 1;
        publish_twist(&cmd_publisher, cmd_seq, msg.header.seq, now_ns);
    })?;

    let mut image_stats = LatencyWindow::new("cam_front");
    let image_global_cb = Rc::clone(&image_global);
    let slow_ms = options.slow_ms;
    node.create_subscriber::<Image640x480, _>(CAMERA_TOPIC, Qos::Sensor, move |msg| {
        // Measure delivery latency at callback entry, before simulating slow inference.
        let latency_ns = monotonic_now_ns().saturating_sub(msg.header.timestamp_ns);
        image_stats.record(msg.header.seq, latency_ns);
        image_global_cb.borrow_mut().record(latency_ns);
        if slow_ms > 0 {
            std::thread::sleep(Duration::from_millis(slow_ms));
        }
    })?;

    println!(
        "algo_sim: subscribed to {IMU_TOPIC} and {CAMERA_TOPIC}, publishing {CMD_TOPIC} \
         (slow-ms={slow_ms}, Ctrl+C to stop)"
    );
    let result = node.spin();
    print_global("imu", &imu_global);
    print_global("cam_front", &image_global);
    result
}

fn print_global(label: &str, global: &Rc<RefCell<GlobalLatency>>) {
    let mut global = global.borrow_mut();
    let count = global.len;
    if count == 0 {
        println!("[global][{label}] no samples");
        return;
    }
    global.samples[..count].sort_unstable();
    let p50 = percentile(&global.samples[..count], 50);
    let p99 = percentile(&global.samples[..count], 99);
    let max = global.samples[count - 1];
    println!(
        "[global][{label}] samples={count} P50 {:>8.1} us | P99 {:>8.1} us | Max {:>8.1} us | dropped {}",
        ns_to_us(p50),
        ns_to_us(p99),
        ns_to_us(max),
        global.dropped,
    );
}

fn publish_twist(publisher: &Publisher<TwistCmd>, seq: u64, source_seq: u64, now_ns: u64) {
    let sample = match publisher.loan_uninit() {
        Ok(sample) => sample,
        Err(e) => {
            eprintln!("algo_sim: failed to loan TwistCmd: {e}");
            return;
        }
    };
    let cmd = TwistCmd {
        header: MsgHeader {
            seq,
            timestamp_ns: now_ns,
        },
        linear_x: 0.25,
        linear_y: 0.0,
        angular_z: ((source_seq % 21) as f32 - 10.0) * 0.01,
    };
    if let Err(e) = sample.write_payload(cmd).send() {
        eprintln!("algo_sim: failed to send TwistCmd: {e}");
    }
}

/// Fixed-size latency accumulator. It reports once every [`WINDOW`] samples and is reset
/// afterwards; `sort_unstable` sorts in place without allocating.
/// Fixed-capacity run-wide latency samples for the final percentile summary.
struct GlobalLatency {
    samples: [u64; GLOBAL_CAP],
    len: usize,
    dropped: u64,
}

impl GlobalLatency {
    fn new() -> Self {
        Self {
            samples: [0; GLOBAL_CAP],
            len: 0,
            dropped: 0,
        }
    }

    fn record(&mut self, latency_ns: u64) {
        if self.len < GLOBAL_CAP {
            self.samples[self.len] = latency_ns;
            self.len += 1;
        } else {
            self.dropped += 1;
        }
    }
}

struct LatencyWindow {
    label: &'static str,
    samples: [u64; WINDOW],
    len: usize,
    frames: u64,
    last_seq: Option<u64>,
    seq_gaps: u64,
    out_of_order: u64,
}

impl LatencyWindow {
    fn new(label: &'static str) -> Self {
        Self {
            label,
            samples: [0; WINDOW],
            len: 0,
            frames: 0,
            last_seq: None,
            seq_gaps: 0,
            out_of_order: 0,
        }
    }

    fn record(&mut self, seq: u64, latency_ns: u64) {
        if let Some(last) = self.last_seq {
            if seq <= last {
                self.out_of_order += 1;
                eprintln!("OUT_OF_ORDER topic={} seq={seq} last={last}", self.label);
            } else {
                self.seq_gaps += seq - last - 1;
            }
        }
        self.last_seq = Some(seq);

        self.frames += 1;
        self.samples[self.len] = latency_ns;
        self.len += 1;
        if self.len == WINDOW {
            self.report();
            self.len = 0;
        }
    }

    fn report(&mut self) {
        self.samples.sort_unstable();
        let p50 = percentile(&self.samples, 50);
        let p99 = percentile(&self.samples, 99);
        let max = self.samples[WINDOW - 1];
        println!(
            "[{}] frames {:>6}: P50 {:>8.1} us | P99 {:>8.1} us | Max {:>8.1} us | \
             seq_gaps {} | oow {}",
            self.label,
            self.frames,
            ns_to_us(p50),
            ns_to_us(p99),
            ns_to_us(max),
            self.seq_gaps,
            self.out_of_order,
        );
    }
}

/// Nearest-rank percentile over an ascending slice.
fn percentile(sorted: &[u64], percent: usize) -> u64 {
    assert!(!sorted.is_empty(), "percentile of an empty slice");
    let rank = (percent * sorted.len()).div_ceil(100);
    sorted[rank.saturating_sub(1).min(sorted.len() - 1)]
}

fn ns_to_us(ns: u64) -> f64 {
    ns as f64 / 1_000.0
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn percentile_uses_nearest_rank() {
        let mut samples = [0u64; WINDOW];
        for (index, sample) in samples.iter_mut().enumerate() {
            *sample = (index + 1) as u64;
        }
        samples.sort_unstable();

        assert_eq!(percentile(&samples, 50), 50);
        assert_eq!(percentile(&samples, 99), 99);
        assert_eq!(percentile(&samples, 100), 100);
    }

    #[test]
    fn parses_slow_ms_in_both_forms() {
        let separate = ["--slow-ms", "100"].into_iter().map(String::from);
        assert_eq!(
            parse_options(separate).unwrap(),
            Some(Options { slow_ms: 100 })
        );

        let attached = ["--slow-ms=250"].into_iter().map(String::from);
        assert_eq!(
            parse_options(attached).unwrap(),
            Some(Options { slow_ms: 250 })
        );

        let empty = std::iter::empty();
        assert_eq!(parse_options(empty).unwrap(), Some(Options::default()));
    }

    #[test]
    fn rejects_invalid_arguments() {
        let missing = ["--slow-ms"].into_iter().map(String::from);
        assert!(parse_options(missing).is_err());

        let invalid = ["--slow-ms", "fast"].into_iter().map(String::from);
        assert!(parse_options(invalid).is_err());

        let unknown = ["--nope"].into_iter().map(String::from);
        assert!(parse_options(unknown).is_err());

        let help = ["--help"].into_iter().map(String::from);
        assert_eq!(parse_options(help).unwrap(), None);
    }

    #[test]
    fn monotonic_clock_is_non_decreasing() {
        let first = monotonic_now_ns();
        let second = monotonic_now_ns();
        assert!(first > 0);
        assert!(second >= first);
    }
}
