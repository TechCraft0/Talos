//! Offline ROS 1 bag replay for the Talos v0.2 Livox dataset.
//!
//! The player schedules messages by the original bag record timestamps and publishes
//! zero-copy IMU, camera and LiDAR frames to the Talos topics:
//! `/sensor/imu`, `/sensor/cam_front` and `/sensor/lidar`.

mod decode;
mod ros1;

use std::path::PathBuf;
use std::ptr;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::time::Duration;

use anyhow::{anyhow, bail, Context, Result};
use talos_core::{Node, Publisher, Qos};
use talos_msgs::{Image2448x2048, ImuMsg, MsgHeader, PointCloud24k, PointXYZI};

use decode::{decode_image, decode_imu, decode_pointcloud, read_f32, ImageSample, PointCloudView};
use ros1::{BagReader, ConnectionInfo, Control};

const IMU_TOPIC: &str = "/sensor/imu";
const CAMERA_TOPIC: &str = "/sensor/cam_front";
const LIDAR_TOPIC: &str = "/sensor/lidar";

const USAGE: &str = "\
Usage: bag_player --bag <path> [--rate <f64>] [--loop]

Options:
  --bag <path>   ROS 1 .bag file to replay
  --rate <f64>   playback speed multiplier (default: 1.0)
  --loop         restart the bag when it reaches the end
  -h, --help     print this help";

struct Options {
    bag: PathBuf,
    rate: f64,
    loop_play: bool,
}

#[derive(Default)]
struct Counters {
    imu: u64,
    image: u64,
    cloud: u64,
}

#[derive(Default)]
struct Sequences {
    imu: u64,
    image: u64,
    cloud: u64,
}

fn main() {
    match parse_options(std::env::args().skip(1)) {
        Ok(Some(options)) => {
            if let Err(error) = run(options) {
                eprintln!("bag_player: {error:#}");
                std::process::exit(1);
            }
        }
        Ok(None) => println!("{USAGE}"),
        Err(error) => {
            eprintln!("bag_player: {error:#}\n\n{USAGE}");
            std::process::exit(2);
        }
    }
}

fn parse_options(args: impl Iterator<Item = String>) -> Result<Option<Options>> {
    let mut bag = None;
    let mut rate = 1.0f64;
    let mut loop_play = false;
    let mut args = args;

    while let Some(arg) = args.next() {
        if arg == "--bag" {
            let value = args.next().context("`--bag` requires a path")?;
            bag = Some(PathBuf::from(value));
        } else if let Some(value) = arg.strip_prefix("--bag=") {
            bag = Some(PathBuf::from(value));
        } else if arg == "--rate" {
            let value = args.next().context("`--rate` requires a number")?;
            rate = parse_rate(&value)?;
        } else if let Some(value) = arg.strip_prefix("--rate=") {
            rate = parse_rate(value)?;
        } else if arg == "--loop" {
            loop_play = true;
        } else if arg == "-h" || arg == "--help" {
            return Ok(None);
        } else {
            bail!("unexpected argument `{arg}`");
        }
    }

    let bag = bag.context("missing required `--bag <path>`")?;
    Ok(Some(Options {
        bag,
        rate,
        loop_play,
    }))
}

fn parse_rate(value: &str) -> Result<f64> {
    let rate: f64 = value
        .parse()
        .with_context(|| format!("invalid rate `{value}`"))?;
    if !rate.is_finite() || rate <= 0.0 {
        bail!("rate must be a finite positive number");
    }
    Ok(rate)
}

fn run(options: Options) -> Result<()> {
    let shutdown = Arc::new(AtomicBool::new(false));
    let signal_flag = Arc::clone(&shutdown);
    ctrlc::set_handler(move || signal_flag.store(true, Ordering::SeqCst))
        .context("failed to install the Ctrl+C/SIGTERM handler")?;

    let node =
        Node::new("bag_player").map_err(|error| anyhow!("failed to create node: {error}"))?;
    let imu_publisher = node
        .create_publisher::<ImuMsg>(IMU_TOPIC, Qos::Sensor)
        .map_err(|error| anyhow!("failed to create {IMU_TOPIC} publisher: {error}"))?;
    let image_publisher = node
        .create_publisher::<Image2448x2048>(CAMERA_TOPIC, Qos::Sensor)
        .map_err(|error| anyhow!("failed to create {CAMERA_TOPIC} publisher: {error}"))?;
    let cloud_publisher = node
        .create_publisher::<PointCloud24k>(LIDAR_TOPIC, Qos::Sensor)
        .map_err(|error| anyhow!("failed to create {LIDAR_TOPIC} publisher: {error}"))?;

    println!(
        "bag_player: bag={} rate={:.2} loop={}",
        options.bag.display(),
        options.rate,
        options.loop_play
    );
    println!("bag_player: /livox/imu -> {IMU_TOPIC}, /image -> {CAMERA_TOPIC}, /livox/points -> {LIDAR_TOPIC}");

    let mut reader = BagReader::open(&options.bag)?;
    let mut counters = Counters::default();
    let mut sequences = Sequences::default();

    loop {
        // The bag record timestamps of the Livox IMU are compressed into short write
        // bursts, while the sensor's own Header.stamp advances at the real 200 Hz
        // cadence. Each topic is therefore scheduled from its first bag-record position
        // plus the deltas of its own message header clock.
        let mut timeline: Option<(u64, u64)> = None; // (bag start, wall start)
        let mut imu_clock: Option<TopicClock> = None;
        let mut image_clock: Option<TopicClock> = None;
        let mut cloud_clock: Option<TopicClock> = None;
        {
            let mut on_message =
                |connection: &ConnectionInfo, bag_time_ns: u64, data: &[u8]| -> Result<Control> {
                    if shutdown.load(Ordering::Relaxed) {
                        return Ok(Control::Stop);
                    }

                    let (bag_start_ns, wall_start_ns) = match timeline {
                        Some(value) => value,
                        None => {
                            let now = monotonic_now_ns();
                            timeline = Some((bag_time_ns, now));
                            (bag_time_ns, now)
                        }
                    };

                    match (connection.topic.as_str(), connection.message_type.as_str()) {
                        ("/livox/imu", "sensor_msgs/Imu") => {
                            let sample = decode_imu(data)?;
                            let target_ns = schedule_target(
                                &mut imu_clock,
                                bag_time_ns,
                                sample.stamp_ns,
                                bag_start_ns,
                                wall_start_ns,
                                options.rate,
                            );
                            if !wait_until(target_ns, &shutdown) {
                                return Ok(Control::Stop);
                            }
                            sequences.imu += 1;
                            publish_imu(&imu_publisher, sequences.imu, &sample)?;
                            counters.imu += 1;
                        }
                        ("/image", "sensor_msgs/Image") => {
                            let sample = decode_image(data)?;
                            let target_ns = schedule_target(
                                &mut image_clock,
                                bag_time_ns,
                                sample.stamp_ns,
                                bag_start_ns,
                                wall_start_ns,
                                options.rate,
                            );
                            if !wait_until(target_ns, &shutdown) {
                                return Ok(Control::Stop);
                            }
                            sequences.image += 1;
                            publish_image(&image_publisher, sequences.image, &sample)?;
                            counters.image += 1;
                        }
                        ("/livox/points", "sensor_msgs/PointCloud2") => {
                            let sample = decode_pointcloud(data)?;
                            let target_ns = schedule_target(
                                &mut cloud_clock,
                                bag_time_ns,
                                sample.stamp_ns,
                                bag_start_ns,
                                wall_start_ns,
                                options.rate,
                            );
                            if !wait_until(target_ns, &shutdown) {
                                return Ok(Control::Stop);
                            }
                            sequences.cloud += 1;
                            publish_cloud(&cloud_publisher, sequences.cloud, &sample)?;
                            counters.cloud += 1;
                        }
                        _ => {}
                    }

                    Ok(Control::Continue)
                };
            reader.replay(&mut on_message)?;
        }

        if shutdown.load(Ordering::Relaxed) || !options.loop_play {
            break;
        }
        println!(
            "bag_player: loop restart (imu={} image={} cloud={})",
            counters.imu, counters.image, counters.cloud
        );
    }

    println!(
        "bag_player: stopped; imu={} image={} cloud={}",
        counters.imu, counters.image, counters.cloud
    );
    Ok(())
}

fn publish_imu(publisher: &Publisher<ImuMsg>, seq: u64, sample: &decode::ImuSample) -> Result<()> {
    let message = ImuMsg {
        header: MsgHeader {
            seq,
            timestamp_ns: monotonic_now_ns(),
        },
        accel: sample.accel,
        gyro: sample.gyro,
    };
    publisher
        .loan_uninit()
        .map_err(|error| anyhow!("failed to loan IMU sample: {error}"))?
        .write_payload(message)
        .send()
        .map_err(|error| anyhow!("failed to send IMU sample: {error}"))?;
    Ok(())
}

fn publish_image(
    publisher: &Publisher<Image2448x2048>,
    seq: u64,
    sample: &ImageSample<'_>,
) -> Result<()> {
    let mut loaned = publisher
        .loan_uninit()
        .map_err(|error| anyhow!("failed to loan camera frame: {error}"))?;

    // SAFETY: all fields are initialized before `assume_init`; `data` is written with
    // `copy_nonoverlapping` from a slice validated to contain exactly DATA_LEN bytes.
    // The 15MB image is never materialized on the stack or passed by value.
    unsafe {
        let payload = loaned.payload_mut().as_mut_ptr();
        ptr::addr_of_mut!((*payload).width).write(sample.width);
        ptr::addr_of_mut!((*payload).height).write(sample.height);
        ptr::addr_of_mut!((*payload).encoding).write(sample.encoding);
        ptr::copy_nonoverlapping(
            sample.data.as_ptr(),
            ptr::addr_of_mut!((*payload).data).cast::<u8>(),
            Image2448x2048::DATA_LEN,
        );
        ptr::addr_of_mut!((*payload).header).write(MsgHeader {
            seq,
            timestamp_ns: monotonic_now_ns(),
        });
    }

    // SAFETY: the payload was fully initialized above.
    let sample = unsafe { loaned.assume_init() };
    sample
        .send()
        .map_err(|error| anyhow!("failed to send camera frame: {error}"))?;
    Ok(())
}

fn publish_cloud(
    publisher: &Publisher<PointCloud24k>,
    seq: u64,
    sample: &PointCloudView<'_>,
) -> Result<()> {
    let mut loaned = publisher
        .loan_uninit()
        .map_err(|error| anyhow!("failed to loan point cloud: {error}"))?;

    // SAFETY: header/count and every point are initialized before `assume_init`. The
    // unused tail of the fixed array is zeroed so the whole payload is valid.
    unsafe {
        let payload = loaned.payload_mut().as_mut_ptr();
        ptr::addr_of_mut!((*payload).count).write(sample.count as u32);
        let points = ptr::addr_of_mut!((*payload).points).cast::<PointXYZI>();
        ptr::write_bytes(points, 0, PointCloud24k::MAX_POINTS);

        for index in 0..sample.count {
            let base = index * sample.point_step;
            let intensity = sample
                .intensity_offset
                .map_or(0.0, |offset| read_f32(sample.data, base + offset));
            points.add(index).write(PointXYZI {
                x: read_f32(sample.data, base + sample.x_offset),
                y: read_f32(sample.data, base + sample.y_offset),
                z: read_f32(sample.data, base + sample.z_offset),
                intensity,
            });
        }

        ptr::addr_of_mut!((*payload).header).write(MsgHeader {
            seq,
            timestamp_ns: monotonic_now_ns(),
        });
    }

    // SAFETY: the payload was fully initialized above.
    let sample = unsafe { loaned.assume_init() };
    sample
        .send()
        .map_err(|error| anyhow!("failed to send point cloud: {error}"))?;
    Ok(())
}

struct TopicClock {
    first_bag_ns: u64,
    first_header_ns: u64,
}

fn schedule_target(
    clock: &mut Option<TopicClock>,
    bag_time_ns: u64,
    header_ns: u64,
    bag_start_ns: u64,
    wall_start_ns: u64,
    rate: f64,
) -> u64 {
    let effective_header_ns = if header_ns == 0 {
        bag_time_ns
    } else {
        header_ns
    };
    let clock = clock.get_or_insert(TopicClock {
        first_bag_ns: bag_time_ns,
        first_header_ns: effective_header_ns,
    });
    let first_offset_ns = clock.first_bag_ns.saturating_sub(bag_start_ns);
    let delta_ns = if header_ns == 0 {
        bag_time_ns.saturating_sub(clock.first_bag_ns)
    } else {
        effective_header_ns.saturating_sub(clock.first_header_ns)
    };
    let offset_ns = first_offset_ns.saturating_add(delta_ns);
    wall_start_ns.saturating_add((offset_ns as f64 / rate) as u64)
}

fn wait_until(target_ns: u64, shutdown: &AtomicBool) -> bool {
    loop {
        if shutdown.load(Ordering::Relaxed) {
            return false;
        }
        let now = monotonic_now_ns();
        if now >= target_ns {
            return true;
        }
        let remaining = target_ns - now;
        std::thread::sleep(Duration::from_nanos(remaining.min(5_000_000)));
    }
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
