//! `talos hz`: subscribe to a Talos topic and report its rate and inter-frame jitter.

use std::cell::RefCell;
use std::fmt::Debug;
use std::rc::Rc;
use std::time::Duration;

use anyhow::{anyhow, bail, Result};
use iceoryx2::config::Config;
use iceoryx2::prelude::{MessagingPattern, ServiceName, ZeroCopySend};
use iceoryx2::service::{ipc, Service as _, ServiceDetails};
use talos_core::{Node, Qos};
use talos_msgs::{Image2448x2048, Image640x480, ImuMsg, PointCloud24k, PointCloud64k, TwistCmd};

const REPORT_PERIOD: Duration = Duration::from_secs(1);
const MAX_INTERVALS: usize = 512;

pub fn run(topic: &str, requested: Option<&str>) -> Result<()> {
    let name = topic.strip_prefix('/').unwrap_or(topic);
    let service_name =
        ServiceName::new(name).map_err(|e| anyhow!("invalid topic `{topic}`: {e}"))?;
    let details = ipc::Service::details(
        &service_name,
        Config::global_config(),
        MessagingPattern::PublishSubscribe,
    )
    .map_err(|e| anyhow!("failed to inspect topic `{topic}`: {e}"))?;
    let Some(details) = details else {
        bail!("no active publisher on `{topic}` (start a publisher node first)");
    };

    let kind = match requested {
        Some(kind) => kind,
        None => detect_kind(&details)?,
    };

    match kind {
        "imu" => run_typed::<ImuMsg>(topic, Qos::Sensor),
        "image" => run_typed::<Image640x480>(topic, Qos::Sensor),
        "image2448" | "camera" => run_typed::<Image2448x2048>(topic, Qos::Sensor),
        "lidar" | "pointcloud" => run_typed::<PointCloud24k>(topic, Qos::Sensor),
        "lidar64" | "pointcloud64" => run_typed::<PointCloud64k>(topic, Qos::Sensor),
        "twist" => run_typed::<TwistCmd>(topic, Qos::Reliable),
        other => {
            bail!(
                "unknown message type `{other}`; expected imu, image, image2448, lidar, \
                 lidar64 or twist"
            )
        }
    }
}

fn detect_kind(details: &ServiceDetails<ipc::Service>) -> Result<&'static str> {
    let type_name = details
        .static_details
        .publish_subscribe()
        .message_type_details()
        .payload
        .type_name()
        .to_string();
    match type_name.as_str() {
        "talos_msgs/ImuMsg" => Ok("imu"),
        "talos_msgs/Image640x480" => Ok("image"),
        "talos_msgs/Image2448x2048" => Ok("image2448"),
        "talos_msgs/PointCloud24k" => Ok("lidar"),
        "talos_msgs/PointCloud64k" => Ok("lidar64"),
        "talos_msgs/TwistCmd" => Ok("twist"),
        other => bail!(
            "topic payload type `{other}` is not supported by talos hz; \
             pass --type imu|image|image2448|lidar|lidar64|twist explicitly"
        ),
    }
}

fn run_typed<T>(topic: &str, qos: Qos) -> Result<()>
where
    T: ZeroCopySend + Debug + 'static,
{
    let mut node = Node::new("talos-hz").map_err(|e| anyhow!("failed to create hz node: {e}"))?;

    let state = Rc::new(RefCell::new(HzState::new(monotonic_now_ns())));
    let sample_state = Rc::clone(&state);
    node.create_subscriber::<T, _>(topic, qos, move |_sample: &T| {
        let now = monotonic_now_ns();
        sample_state.borrow_mut().on_sample(now);
    })
    .map_err(|e| anyhow!("failed to subscribe to `{topic}`: {e}"))?;

    let report_state = Rc::clone(&state);
    let label = topic.to_owned();
    node.create_timer(REPORT_PERIOD, move || {
        let report = report_state.borrow_mut().report(monotonic_now_ns());
        println!(
            "[{label}] Hz={:.1} jitter={:.1}us frames={}",
            report.hz, report.jitter_us, report.frames
        );
    })
    .map_err(|e| anyhow!("failed to create hz timer: {e}"))?;

    println!("talos hz: topic={topic} qos={qos:?} window=1s (Ctrl+C to stop)");
    node.spin()
        .map_err(|e| anyhow!("hz event loop failed: {e}"))
}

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

struct HzState {
    window_start_ns: u64,
    window_frames: u64,
    last_sample_ns: Option<u64>,
    intervals: [u64; MAX_INTERVALS],
    interval_len: usize,
}

struct HzReport {
    hz: f64,
    jitter_us: f64,
    frames: u64,
}

impl HzState {
    fn new(now_ns: u64) -> Self {
        Self {
            window_start_ns: now_ns,
            window_frames: 0,
            last_sample_ns: None,
            intervals: [0; MAX_INTERVALS],
            interval_len: 0,
        }
    }

    fn on_sample(&mut self, now_ns: u64) {
        self.window_frames += 1;
        if let Some(last) = self.last_sample_ns {
            if self.interval_len < MAX_INTERVALS {
                self.intervals[self.interval_len] = now_ns.saturating_sub(last);
                self.interval_len += 1;
            }
        }
        self.last_sample_ns = Some(now_ns);
    }

    fn report(&mut self, now_ns: u64) -> HzReport {
        let elapsed_ns = now_ns.saturating_sub(self.window_start_ns).max(1);
        let hz = self.window_frames as f64 * 1_000_000_000.0 / elapsed_ns as f64;

        let count = self.interval_len;
        let jitter_us = if count > 1 {
            let intervals = &self.intervals[..count];
            let mean = intervals.iter().sum::<u64>() as f64 / count as f64;
            let variance = intervals
                .iter()
                .map(|&interval| {
                    let delta = interval as f64 - mean;
                    delta * delta
                })
                .sum::<f64>()
                / count as f64;
            variance.sqrt() / 1_000.0
        } else {
            0.0
        };

        let report = HzReport {
            hz,
            jitter_us,
            frames: self.window_frames,
        };
        self.window_start_ns = now_ns;
        self.window_frames = 0;
        self.interval_len = 0;
        report
    }
}
