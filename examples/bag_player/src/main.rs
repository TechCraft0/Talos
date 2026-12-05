//! Offline ROS 1 bag replay for Talos.
//!
//! Supports the Livox bags (IMU + 2448x2048 camera + 24k LiDAR) and the M2DGR bags
//! (IMU + 640x480 JPEG camera + 49k Velodyne LiDAR). Topic names and payload types are
//! detected from the bag unless explicitly overridden on the command line.
//!
//! Every frame is published zero-copy to `/sensor/imu`, `/sensor/cam_front` and
//! `/sensor/lidar`.

mod decode;
mod ros1;

use std::path::PathBuf;
use std::ptr;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::time::Duration;

use anyhow::{anyhow, bail, Context, Result};
use talos_core::{Node, Publisher, Qos};
use talos_msgs::{
    Image2448x2048, Image640x480, ImuMsg, MsgHeader, PointCloud24k, PointCloud64k, PointXYZI,
};

use decode::{
    decode_compressed_image, decode_image, decode_imu, decode_pointcloud, read_f32, ImageSample,
    PixelEncoding, PointCloudView,
};
use ros1::{BagReader, ConnectionInfo, Control};

const DEFAULT_IMU_TOPIC: &str = "/sensor/imu";
const DEFAULT_CAMERA_TOPIC: &str = "/sensor/cam_front";
const DEFAULT_LIDAR_TOPIC: &str = "/sensor/lidar";

const LIVOX_IMU_TOPIC: &str = "/livox/imu";
const LIVOX_CAMERA_TOPIC: &str = "/image";
const LIVOX_LIDAR_TOPIC: &str = "/livox/points";

const USAGE: &str = "\
Usage: bag_player --bag <path> [options]

Options:
  --bag <path>             ROS 1 .bag file to replay
  --rate <f64>             playback speed multiplier (default: 1.0)
  --loop                   restart the bag when it reaches the end
  --imu-topic <topic>      source IMU topic (default: /livox/imu)
  --image-topic <topic>    source image topic (default: /image)
  --cloud-topic <topic>    source point cloud topic (default: /livox/points)
  --image-type <type>      auto | 640x480 | 2448x2048 (default: auto)
  --cloud-type <type>      auto | 24k | 64k (default: auto)
  -h, --help               print this help";

struct Options {
    bag: PathBuf,
    rate: f64,
    loop_play: bool,
    imu_topic: String,
    image_topic: String,
    cloud_topic: String,
    image_kind: Option<ImageKind>,
    cloud_kind: Option<CloudKind>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum ImageKind {
    Image640x480,
    Image2448x2048,
}

impl ImageKind {
    fn detect(width: u32, height: u32) -> Result<Self> {
        match (width, height) {
            (640, 480) => Ok(Self::Image640x480),
            (2448, 2048) => Ok(Self::Image2448x2048),
            other => bail!(
                "image is {}x{}; bag_player supports 640x480 and 2448x2048 frames",
                other.0,
                other.1
            ),
        }
    }

    fn label(self) -> &'static str {
        match self {
            Self::Image640x480 => "Image640x480",
            Self::Image2448x2048 => "Image2448x2048",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum CloudKind {
    PointCloud24k,
    PointCloud64k,
}

impl CloudKind {
    fn label(self) -> &'static str {
        match self {
            Self::PointCloud24k => "PointCloud24k",
            Self::PointCloud64k => "PointCloud64k",
        }
    }

    fn capacity(self) -> usize {
        match self {
            Self::PointCloud24k => PointCloud24k::MAX_POINTS,
            Self::PointCloud64k => PointCloud64k::MAX_POINTS,
        }
    }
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

enum ImagePublisher {
    Small(Publisher<Image640x480>),
    Large(Publisher<Image2448x2048>),
}

enum CloudPublisher {
    Small(Publisher<PointCloud24k>),
    Large(Publisher<PointCloud64k>),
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
    let mut imu_topic = LIVOX_IMU_TOPIC.to_owned();
    let mut image_topic = LIVOX_CAMERA_TOPIC.to_owned();
    let mut cloud_topic = LIVOX_LIDAR_TOPIC.to_owned();
    let mut image_kind = None;
    let mut cloud_kind = None;
    let mut args = args;

    while let Some(arg) = args.next() {
        match arg.as_str() {
            "--bag" => bag = Some(PathBuf::from(next_value(&mut args, "--bag")?)),
            "--rate" => {
                rate = parse_rate(&next_value(&mut args, "--rate")?)?;
            }
            "--loop" => loop_play = true,
            "--imu-topic" => imu_topic = next_value(&mut args, "--imu-topic")?,
            "--image-topic" => image_topic = next_value(&mut args, "--image-topic")?,
            "--cloud-topic" => cloud_topic = next_value(&mut args, "--cloud-topic")?,
            "--image-type" => {
                image_kind = Some(parse_image_kind(&next_value(&mut args, "--image-type")?)?)
            }
            "--cloud-type" => {
                cloud_kind = Some(parse_cloud_kind(&next_value(&mut args, "--cloud-type")?)?)
            }
            "-h" | "--help" => return Ok(None),
            other => {
                if let Some(value) = other.strip_prefix("--bag=") {
                    bag = Some(PathBuf::from(value));
                } else if let Some(value) = other.strip_prefix("--rate=") {
                    rate = parse_rate(value)?;
                } else if let Some(value) = other.strip_prefix("--imu-topic=") {
                    imu_topic = value.to_owned();
                } else if let Some(value) = other.strip_prefix("--image-topic=") {
                    image_topic = value.to_owned();
                } else if let Some(value) = other.strip_prefix("--cloud-topic=") {
                    cloud_topic = value.to_owned();
                } else if let Some(value) = other.strip_prefix("--image-type=") {
                    image_kind = Some(parse_image_kind(value)?);
                } else if let Some(value) = other.strip_prefix("--cloud-type=") {
                    cloud_kind = Some(parse_cloud_kind(value)?);
                } else {
                    bail!("unexpected argument `{other}`");
                }
            }
        }
    }

    let bag = bag.context("missing required `--bag <path>`")?;
    Ok(Some(Options {
        bag,
        rate,
        loop_play,
        imu_topic,
        image_topic,
        cloud_topic,
        image_kind,
        cloud_kind,
    }))
}

fn next_value(args: &mut impl Iterator<Item = String>, flag: &str) -> Result<String> {
    args.next()
        .with_context(|| format!("`{flag}` requires a value"))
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

fn parse_image_kind(value: &str) -> Result<ImageKind> {
    match value {
        "640x480" | "image640" => Ok(ImageKind::Image640x480),
        "2448x2048" | "image2448" => Ok(ImageKind::Image2448x2048),
        other => bail!("unknown image type `{other}`; expected auto, 640x480 or 2448x2048"),
    }
}

fn parse_cloud_kind(value: &str) -> Result<CloudKind> {
    match value {
        "24k" | "pointcloud24k" => Ok(CloudKind::PointCloud24k),
        "64k" | "pointcloud64k" => Ok(CloudKind::PointCloud64k),
        other => bail!("unknown cloud type `{other}`; expected auto, 24k or 64k"),
    }
}

fn run(options: Options) -> Result<()> {
    let shutdown = Arc::new(AtomicBool::new(false));
    let signal_flag = Arc::clone(&shutdown);
    ctrlc::set_handler(move || signal_flag.store(true, Ordering::SeqCst))
        .context("failed to install the Ctrl+C/SIGTERM handler")?;

    let node =
        Node::new("bag_player").map_err(|error| anyhow!("failed to create node: {error}"))?;

    println!(
        "bag_player: bag={} rate={:.2} loop={}",
        options.bag.display(),
        options.rate,
        options.loop_play
    );
    println!(
        "bag_player: {} -> {}, {} -> {}, {} -> {}",
        options.imu_topic,
        DEFAULT_IMU_TOPIC,
        options.image_topic,
        DEFAULT_CAMERA_TOPIC,
        options.cloud_topic,
        DEFAULT_LIDAR_TOPIC,
    );
    println!("bag_player: payload types are selected from the first frame of each topic");

    let mut reader = BagReader::open(&options.bag)?;
    let mut counters = Counters::default();
    let mut sequences = Sequences::default();
    let mut imu_publisher: Option<Publisher<ImuMsg>> = None;
    let mut image_publisher: Option<ImagePublisher> = None;
    let mut cloud_publisher: Option<CloudPublisher> = None;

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

                    if connection.topic == options.imu_topic
                        && connection.message_type == "sensor_msgs/Imu"
                    {
                        let sample = decode_imu(data)?;
                        if imu_publisher.is_none() {
                            imu_publisher = Some(
                                node.create_publisher::<ImuMsg>(DEFAULT_IMU_TOPIC, Qos::Sensor)
                                    .map_err(|error| {
                                        anyhow!(
                                            "failed to create {DEFAULT_IMU_TOPIC} publisher: \
                                             {error}"
                                        )
                                    })?,
                            );
                            println!("bag_player: publishing ImuMsg on {DEFAULT_IMU_TOPIC}");
                        }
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
                        let publisher = imu_publisher.as_ref().expect("publisher created above");
                        publish_imu(publisher, sequences.imu, &sample)?;
                        counters.imu += 1;
                    } else if connection.topic == options.image_topic {
                        let sample = match connection.message_type.as_str() {
                            "sensor_msgs/Image" => decode_image(data)?,
                            "sensor_msgs/CompressedImage" => decode_compressed_image(data)?,
                            _ => return Ok(Control::Continue),
                        };
                        if image_publisher.is_none() {
                            let detected = ImageKind::detect(sample.width, sample.height)?;
                            let kind = match options.image_kind {
                                Some(requested) if requested != detected => bail!(
                                    "--image-type {} does not match the first {}x{} frame",
                                    requested.label(),
                                    sample.width,
                                    sample.height
                                ),
                                Some(requested) => requested,
                                None => detected,
                            };
                            image_publisher = Some(match kind {
                                ImageKind::Image640x480 => ImagePublisher::Small(
                                    node.create_publisher::<Image640x480>(
                                        DEFAULT_CAMERA_TOPIC,
                                        Qos::Sensor,
                                    )
                                    .map_err(|error| {
                                        anyhow!(
                                            "failed to create {DEFAULT_CAMERA_TOPIC} publisher: \
                                             {error}"
                                        )
                                    })?,
                                ),
                                ImageKind::Image2448x2048 => ImagePublisher::Large(
                                    node.create_publisher::<Image2448x2048>(
                                        DEFAULT_CAMERA_TOPIC,
                                        Qos::Sensor,
                                    )
                                    .map_err(|error| {
                                        anyhow!(
                                            "failed to create {DEFAULT_CAMERA_TOPIC} publisher: \
                                             {error}"
                                        )
                                    })?,
                                ),
                            });
                            println!(
                                "bag_player: publishing {} on {DEFAULT_CAMERA_TOPIC}",
                                kind.label()
                            );
                        }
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
                        let publisher = image_publisher.as_ref().expect("publisher created above");
                        publish_image(publisher, sequences.image, &sample)?;
                        counters.image += 1;
                    } else if connection.topic == options.cloud_topic
                        && connection.message_type == "sensor_msgs/PointCloud2"
                    {
                        let sample = decode_pointcloud(data)?;
                        if cloud_publisher.is_none() {
                            let kind = match options.cloud_kind {
                                Some(requested) if sample.count > requested.capacity() => bail!(
                                    "--cloud-type {} cannot hold the first frame with {} points",
                                    requested.label(),
                                    sample.count
                                ),
                                Some(requested) => requested,
                                None if sample.count > PointCloud24k::MAX_POINTS => {
                                    CloudKind::PointCloud64k
                                }
                                None => CloudKind::PointCloud24k,
                            };
                            cloud_publisher = Some(match kind {
                                CloudKind::PointCloud24k => CloudPublisher::Small(
                                    node.create_publisher::<PointCloud24k>(
                                        DEFAULT_LIDAR_TOPIC,
                                        Qos::Sensor,
                                    )
                                    .map_err(|error| {
                                        anyhow!(
                                            "failed to create {DEFAULT_LIDAR_TOPIC} publisher: \
                                             {error}"
                                        )
                                    })?,
                                ),
                                CloudKind::PointCloud64k => CloudPublisher::Large(
                                    node.create_publisher::<PointCloud64k>(
                                        DEFAULT_LIDAR_TOPIC,
                                        Qos::Sensor,
                                    )
                                    .map_err(|error| {
                                        anyhow!(
                                            "failed to create {DEFAULT_LIDAR_TOPIC} publisher: \
                                             {error}"
                                        )
                                    })?,
                                ),
                            });
                            println!(
                                "bag_player: publishing {} on {DEFAULT_LIDAR_TOPIC}",
                                kind.label()
                            );
                        }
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
                        let publisher = cloud_publisher.as_ref().expect("publisher created above");
                        publish_cloud(publisher, sequences.cloud, &sample)?;
                        counters.cloud += 1;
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

/// Reads the first message of each configured topic to determine the payload types that
fn publish_imu(publisher: &Publisher<ImuMsg>, seq: u64, sample: &decode::ImuSample) -> Result<()> {
    let message = ImuMsg {
        header: MsgHeader {
            seq,
            timestamp_ns: monotonic_now_ns(),
        },
        accel: sample.accel,
        gyro: sample.gyro,
        orientation: sample.orientation,
    };
    publisher
        .loan_uninit()
        .map_err(|error| anyhow!("failed to loan IMU sample: {error}"))?
        .write_payload(message)
        .send()
        .map_err(|error| anyhow!("failed to send IMU sample: {error}"))?;
    Ok(())
}

fn publish_image(publisher: &ImagePublisher, seq: u64, sample: &ImageSample<'_>) -> Result<()> {
    match publisher {
        ImagePublisher::Small(publisher) => publish_image_640(publisher, seq, sample),
        ImagePublisher::Large(publisher) => publish_image_2448(publisher, seq, sample),
    }
}

fn publish_image_640(
    publisher: &Publisher<Image640x480>,
    seq: u64,
    sample: &ImageSample<'_>,
) -> Result<()> {
    if (sample.width, sample.height) != (Image640x480::WIDTH, Image640x480::HEIGHT) {
        bail!(
            "expected a {}x{} image, bag contains {}x{}",
            Image640x480::WIDTH,
            Image640x480::HEIGHT,
            sample.width,
            sample.height
        );
    }
    if sample.data.len() != Image640x480::DATA_LEN {
        bail!(
            "image payload is {} bytes, expected {}",
            sample.data.len(),
            Image640x480::DATA_LEN
        );
    }

    let mut loaned = publisher
        .loan_uninit()
        .map_err(|error| anyhow!("failed to loan camera frame: {error}"))?;

    // SAFETY: every field is initialized before `assume_init`; the pixels are copied
    // (channel-swapped when needed) directly into shared memory.
    unsafe {
        let payload = loaned.payload_mut().as_mut_ptr();
        ptr::addr_of_mut!((*payload).width).write(Image640x480::WIDTH);
        ptr::addr_of_mut!((*payload).height).write(Image640x480::HEIGHT);
        let destination = ptr::addr_of_mut!((*payload).data).cast::<u8>();
        match sample.encoding {
            // Image640x480 has no encoding field; the Talos convention is RGB8.
            PixelEncoding::Rgb8 => {
                ptr::copy_nonoverlapping(sample.data.as_ptr(), destination, Image640x480::DATA_LEN)
            }
            PixelEncoding::Bgr8 => {
                let source = sample.data.as_ptr();
                for index in (0..Image640x480::DATA_LEN).step_by(3) {
                    *destination.add(index) = *source.add(index + 2);
                    *destination.add(index + 1) = *source.add(index + 1);
                    *destination.add(index + 2) = *source.add(index);
                }
            }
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
        .map_err(|error| anyhow!("failed to send camera frame: {error}"))?;
    Ok(())
}

fn publish_image_2448(
    publisher: &Publisher<Image2448x2048>,
    seq: u64,
    sample: &ImageSample<'_>,
) -> Result<()> {
    if (sample.width, sample.height) != (Image2448x2048::WIDTH, Image2448x2048::HEIGHT) {
        bail!(
            "expected a {}x{} image, bag contains {}x{}",
            Image2448x2048::WIDTH,
            Image2448x2048::HEIGHT,
            sample.width,
            sample.height
        );
    }
    if sample.data.len() != Image2448x2048::DATA_LEN {
        bail!(
            "image payload is {} bytes, expected {}",
            sample.data.len(),
            Image2448x2048::DATA_LEN
        );
    }

    let encoding = match sample.encoding {
        PixelEncoding::Rgb8 => Image2448x2048::ENCODING_RGB8,
        PixelEncoding::Bgr8 => Image2448x2048::ENCODING_BGR8,
    };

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
        ptr::addr_of_mut!((*payload).encoding).write(encoding);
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

fn publish_cloud(publisher: &CloudPublisher, seq: u64, sample: &PointCloudView<'_>) -> Result<()> {
    match publisher {
        CloudPublisher::Small(publisher) => publish_cloud_24k(publisher, seq, sample),
        CloudPublisher::Large(publisher) => publish_cloud_64k(publisher, seq, sample),
    }
}

fn publish_cloud_24k(
    publisher: &Publisher<PointCloud24k>,
    seq: u64,
    sample: &PointCloudView<'_>,
) -> Result<()> {
    if sample.count > PointCloud24k::MAX_POINTS {
        bail!(
            "point cloud has {} points, but PointCloud24k supports at most {}",
            sample.count,
            PointCloud24k::MAX_POINTS
        );
    }

    let mut loaned = publisher
        .loan_uninit()
        .map_err(|error| anyhow!("failed to loan point cloud: {error}"))?;

    // SAFETY: header/count and every point are initialized before `assume_init`. The
    // unused tail of the fixed array is zeroed so the whole payload is valid.
    unsafe {
        let payload = loaned.payload_mut().as_mut_ptr();
        ptr::addr_of_mut!((*payload).count).write(sample.count as u32);
        let points = ptr::addr_of_mut!((*payload).points).cast::<PointXYZI>();
        fill_points(points, PointCloud24k::MAX_POINTS, sample)?;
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

fn publish_cloud_64k(
    publisher: &Publisher<PointCloud64k>,
    seq: u64,
    sample: &PointCloudView<'_>,
) -> Result<()> {
    if sample.count > PointCloud64k::MAX_POINTS {
        bail!(
            "point cloud has {} points, but PointCloud64k supports at most {}",
            sample.count,
            PointCloud64k::MAX_POINTS
        );
    }

    let mut loaned = publisher
        .loan_uninit()
        .map_err(|error| anyhow!("failed to loan point cloud: {error}"))?;

    // SAFETY: header/count and every point are initialized before `assume_init`. The
    // unused tail of the fixed array is zeroed so the whole payload is valid.
    unsafe {
        let payload = loaned.payload_mut().as_mut_ptr();
        ptr::addr_of_mut!((*payload).count).write(sample.count as u32);
        let points = ptr::addr_of_mut!((*payload).points).cast::<PointXYZI>();
        fill_points(points, PointCloud64k::MAX_POINTS, sample)?;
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

/// Writes `sample` into a `[PointXYZI; capacity]` array in shared memory, zeroing the tail.
///
/// # Safety
/// `points` must point to a valid, writable array of at least `capacity` points inside the
/// loaned payload.
unsafe fn fill_points(
    points: *mut PointXYZI,
    capacity: usize,
    sample: &PointCloudView<'_>,
) -> Result<()> {
    if sample.count > capacity {
        bail!(
            "point cloud has {} points, but the payload supports at most {capacity}",
            sample.count
        );
    }
    ptr::write_bytes(points, 0, capacity);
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

#[cfg(test)]
mod tests {
    use super::*;

    fn parse(args: &[&str]) -> Option<Options> {
        parse_options(args.iter().map(|value| (*value).to_owned())).expect("parse options")
    }

    #[test]
    fn default_topics_match_the_livox_bag() {
        let options = parse(&["--bag", "a.bag"]).expect("options");
        assert_eq!(options.imu_topic, LIVOX_IMU_TOPIC);
        assert_eq!(options.image_topic, LIVOX_CAMERA_TOPIC);
        assert_eq!(options.cloud_topic, LIVOX_LIDAR_TOPIC);
        assert_eq!(options.image_kind, None);
        assert_eq!(options.cloud_kind, None);
    }

    #[test]
    fn m2dgr_topic_and_type_overrides_are_parsed() {
        let options = parse(&[
            "--bag",
            "m2dgr.bag",
            "--imu-topic",
            "/camera/imu",
            "--image-topic",
            "/camera/color/image_raw/compressed",
            "--cloud-topic",
            "/velodyne_points",
            "--image-type",
            "640x480",
            "--cloud-type",
            "64k",
        ])
        .expect("options");
        assert_eq!(options.imu_topic, "/camera/imu");
        assert_eq!(options.image_topic, "/camera/color/image_raw/compressed");
        assert_eq!(options.cloud_topic, "/velodyne_points");
        assert_eq!(options.image_kind, Some(ImageKind::Image640x480));
        assert_eq!(options.cloud_kind, Some(CloudKind::PointCloud64k));
    }

    #[test]
    fn equals_form_is_supported() {
        let options = parse(&[
            "--bag=m2dgr.bag",
            "--image-topic=/camera/color/image_raw/compressed",
            "--cloud-type=64k",
        ])
        .expect("options");
        assert_eq!(options.image_topic, "/camera/color/image_raw/compressed");
        assert_eq!(options.cloud_kind, Some(CloudKind::PointCloud64k));
    }

    #[test]
    fn unknown_image_or_cloud_type_is_rejected() {
        assert!(parse_options(
            ["--bag", "a.bag", "--image-type", "nope"]
                .iter()
                .map(|value| (*value).to_owned())
        )
        .is_err());
        assert!(parse_options(
            ["--bag", "a.bag", "--cloud-type", "128k"]
                .iter()
                .map(|value| (*value).to_owned())
        )
        .is_err());
    }

    #[test]
    fn image_kind_detects_supported_frames() {
        assert_eq!(
            ImageKind::detect(640, 480).expect("640x480"),
            ImageKind::Image640x480
        );
        assert_eq!(
            ImageKind::detect(2448, 2048).expect("2448x2048"),
            ImageKind::Image2448x2048
        );
        assert!(ImageKind::detect(1280, 1024).is_err());
    }
}
