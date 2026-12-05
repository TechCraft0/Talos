//! Real-time Rerun visualization for the Talos v0.2 bag streams.
//!
//! Subscribes to:
//! - `/sensor/lidar`   -> `world/lidar` (Points3D, Turbo-colored by height)
//! - `/sensor/cam_front` -> `camera/front` (RGB image, converted from BGR8)
//! - `/sensor/imu`     -> six independent Scalar plots
//!
//! By default a local Rerun Viewer is spawned. Use `--rrd <path>` to write a recording
//! file instead, which is useful on headless machines. If spawning the Viewer fails
//! (for example because `rerun-cli` is not installed), the node falls back to
//! `talos_viz_fallback.rrd` and prints an installation hint.

use std::net::{SocketAddr, TcpStream};
use std::os::unix::process::CommandExt;
use std::path::PathBuf;
use std::process::{Command, Stdio};
use std::sync::{Arc, OnceLock};
use std::time::{Duration, Instant};

use anyhow::{anyhow, bail, Context, Result};
use talos_core::{payload_type_name, Node, Qos};
use talos_msgs::{Image2448x2048, Image640x480, ImuMsg, PointCloud24k, PointCloud64k, PointXYZI};

use rerun::{Color, Image, Points3D, RecordingStream, RecordingStreamBuilder, Scalars};

const IMU_TOPIC: &str = "/sensor/imu";
const CAMERA_TOPIC: &str = "/sensor/cam_front";
const LIDAR_TOPIC: &str = "/sensor/lidar";

const IMU_PATHS: [&str; 6] = [
    "imu/accel/x",
    "imu/accel/y",
    "imu/accel/z",
    "imu/gyro/x",
    "imu/gyro/y",
    "imu/gyro/z",
];

const USAGE: &str = "\
Usage: talos_viz [--rrd <path>] [--img-scale <scale>]

Options:
  --rrd <path>        write a Rerun .rrd file instead of opening a Viewer
  --img-scale <scale> camera downsample factor, 0.1..=1.0 (default: 1.0)
  -h, --help          print this help

If the Viewer cannot be spawned, the node writes talos_viz_fallback.rrd.
Install a matching Viewer with:
  cargo install rerun-cli --version 0.28.2 --locked
";

struct Options {
    rrd: Option<PathBuf>,
    img_scale: f64,
}

fn main() {
    match parse_options(std::env::args().skip(1)) {
        Ok(Some(options)) => {
            if let Err(error) = run(options) {
                eprintln!("talos_viz: {error:#}");
                std::process::exit(1);
            }
        }
        Ok(None) => println!("{USAGE}"),
        Err(error) => {
            eprintln!("talos_viz: {error:#}\n\n{USAGE}");
            std::process::exit(2);
        }
    }
}

fn parse_options(args: impl Iterator<Item = String>) -> Result<Option<Options>> {
    let mut rrd = None;
    let mut img_scale = 1.0f64;
    let mut args = args;

    while let Some(arg) = args.next() {
        if arg == "--rrd" {
            rrd = Some(PathBuf::from(
                args.next().context("`--rrd` requires a path")?,
            ));
        } else if let Some(value) = arg.strip_prefix("--rrd=") {
            rrd = Some(PathBuf::from(value));
        } else if arg == "--img-scale" {
            img_scale = parse_scale(&args.next().context("`--img-scale` requires a value")?)?;
        } else if let Some(value) = arg.strip_prefix("--img-scale=") {
            img_scale = parse_scale(value)?;
        } else if arg == "-h" || arg == "--help" {
            return Ok(None);
        } else {
            bail!("unexpected argument `{arg}`");
        }
    }

    Ok(Some(Options { rrd, img_scale }))
}

fn parse_scale(value: &str) -> Result<f64> {
    let scale: f64 = value
        .parse()
        .with_context(|| format!("invalid image scale `{value}`"))?;
    if !scale.is_finite() || !(0.1..=1.0).contains(&scale) {
        bail!("image scale must be between 0.1 and 1.0");
    }
    Ok(scale)
}

/// Waits until a publish-subscribe service appears on `topic` and returns its payload type
/// name. Returns `None` when no publisher showed up within `timeout`.
fn wait_for_payload(topic: &str, timeout: Duration) -> Option<String> {
    let deadline = Instant::now() + timeout;
    loop {
        if let Some(name) = payload_type_name(topic) {
            return Some(name);
        }
        if Instant::now() >= deadline {
            return None;
        }
        std::thread::sleep(Duration::from_millis(50));
    }
}

fn run(options: Options) -> Result<()> {
    let recording = open_recording(&options)?;

    let mut node =
        Node::new("talos_viz").map_err(|error| anyhow!("failed to create node: {error}"))?;
    let start_ns: Arc<OnceLock<u64>> = Arc::new(OnceLock::new());

    let imu_rec = recording.clone();
    let imu_start = Arc::clone(&start_ns);
    node.create_subscriber::<ImuMsg, _>(IMU_TOPIC, Qos::Sensor, move |msg: &ImuMsg| {
        log_imu(&imu_rec, &imu_start, msg);
    })
    .map_err(|error| anyhow!("failed to subscribe to {IMU_TOPIC}: {error}"))?;

    let camera_rec = recording.clone();
    let camera_start = Arc::clone(&start_ns);
    let img_scale = options.img_scale;
    let mut subscribed = Vec::new();
    match wait_for_payload(CAMERA_TOPIC, Duration::from_secs(10)) {
        Some(name) if name == "talos_msgs/Image640x480" => {
            node.create_subscriber::<Image640x480, _>(
                CAMERA_TOPIC,
                Qos::Sensor,
                move |msg: &Image640x480| {
                    log_camera_640(&camera_rec, &camera_start, msg, img_scale);
                },
            )
            .map_err(|error| anyhow!("failed to subscribe to {CAMERA_TOPIC}: {error}"))?;
            subscribed.push(format!("{CAMERA_TOPIC} ({name})"));
        }
        Some(name) if name == "talos_msgs/Image2448x2048" => {
            node.create_subscriber::<Image2448x2048, _>(
                CAMERA_TOPIC,
                Qos::Sensor,
                move |msg: &Image2448x2048| {
                    log_camera(&camera_rec, &camera_start, msg, img_scale);
                },
            )
            .map_err(|error| anyhow!("failed to subscribe to {CAMERA_TOPIC}: {error}"))?;
            subscribed.push(format!("{CAMERA_TOPIC} ({name})"));
        }
        Some(name) => bail!("unsupported camera payload type `{name}` on {CAMERA_TOPIC}"),
        None => println!("talos_viz: no active publisher on {CAMERA_TOPIC}; skipping camera"),
    }

    let lidar_rec = recording.clone();
    let lidar_start = Arc::clone(&start_ns);
    match wait_for_payload(LIDAR_TOPIC, Duration::from_secs(10)) {
        Some(name) if name == "talos_msgs/PointCloud24k" => {
            node.create_subscriber::<PointCloud24k, _>(
                LIDAR_TOPIC,
                Qos::Sensor,
                move |msg: &PointCloud24k| {
                    log_lidar(&lidar_rec, &lidar_start, msg);
                },
            )
            .map_err(|error| anyhow!("failed to subscribe to {LIDAR_TOPIC}: {error}"))?;
            subscribed.push(format!("{LIDAR_TOPIC} ({name})"));
        }
        Some(name) if name == "talos_msgs/PointCloud64k" => {
            node.create_subscriber::<PointCloud64k, _>(
                LIDAR_TOPIC,
                Qos::Sensor,
                move |msg: &PointCloud64k| {
                    log_lidar_64k(&lidar_rec, &lidar_start, msg);
                },
            )
            .map_err(|error| anyhow!("failed to subscribe to {LIDAR_TOPIC}: {error}"))?;
            subscribed.push(format!("{LIDAR_TOPIC} ({name})"));
        }
        Some(name) => bail!("unsupported lidar payload type `{name}` on {LIDAR_TOPIC}"),
        None => println!("talos_viz: no active publisher on {LIDAR_TOPIC}; skipping lidar"),
    }

    subscribed.push(format!("{IMU_TOPIC} (talos_msgs/ImuMsg)"));
    println!(
        "talos_viz: subscribed to {} (img-scale={img_scale:.2}, Ctrl+C to stop)",
        subscribed.join(", ")
    );

    let spin_result = node.spin();
    let flush_result = recording
        .flush_blocking()
        .map_err(|error| anyhow!("failed to flush Rerun recording: {error}"));

    spin_result.map_err(|error| anyhow!("visualization event loop failed: {error}"))?;
    flush_result?;
    Ok(())
}

fn open_recording(options: &Options) -> Result<RecordingStream> {
    if let Some(path) = &options.rrd {
        let recording = RecordingStreamBuilder::new("talos_viz")
            .save(path)
            .map_err(|error| anyhow!("failed to create {}: {error}", path.display()))?;
        println!("talos_viz: writing Rerun recording to {}", path.display());
        return Ok(recording);
    }

    match open_viewer() {
        Ok(recording) => Ok(recording),
        Err(error) => {
            let fallback = PathBuf::from("talos_viz_fallback.rrd");
            eprintln!(
                "talos_viz: could not start the Rerun Viewer: {error}\n\
                 talos_viz: install a matching Viewer with \
                 `cargo install rerun-cli --version 0.28.2 --locked`\n\
                 talos_viz: falling back to {}",
                fallback.display()
            );
            RecordingStreamBuilder::new("talos_viz")
                .save(&fallback)
                .map_err(|error| anyhow!("failed to create fallback recording: {error}"))
        }
    }
}

/// Connects to an existing Viewer on port 9876, or spawns a detached one.
///
/// We deliberately do not use `RecordingStreamBuilder::spawn()` here: it leaves the Viewer's
/// stdout/stderr inherited. When `talos_viz` is launched by `talos launch`, those are pipes read
/// by the launcher; a detached Viewer would keep them open after `talos_viz` exits and make the
/// launcher hang while joining its output threads. Redirecting the Viewer's stdio to /dev/null
/// keeps the process supervision graph clean.
fn open_viewer() -> Result<RecordingStream> {
    const PORT: u16 = 9876;
    let addr = SocketAddr::from(([127, 0, 0, 1], PORT));

    if !port_open(addr) {
        let viewer = std::env::var("RERUN_VIEWER").unwrap_or_else(|_| "rerun".to_owned());
        let mut command = Command::new(&viewer);
        command
            .arg(format!("--port={PORT}"))
            .arg("--memory-limit=75%")
            .arg("--server-memory-limit=0B")
            .arg("--expect-data-soon")
            .stdin(Stdio::null())
            .stdout(Stdio::null())
            .stderr(Stdio::null());

        // SAFETY: the closure runs in the child between fork and exec and only calls the
        // async-signal-safe `setsid` syscall.
        unsafe {
            command.pre_exec(|| {
                if libc::setsid() == -1 {
                    return Err(std::io::Error::last_os_error());
                }
                Ok(())
            });
        }

        let child = command
            .spawn()
            .map_err(|error| anyhow!("failed to spawn Rerun Viewer `{viewer}`: {error}"))?;
        // The Viewer is intentionally detached; it outlives this process.
        std::mem::forget(child);

        for _ in 0..50 {
            if port_open(addr) {
                break;
            }
            std::thread::sleep(Duration::from_millis(100));
        }
        if !port_open(addr) {
            bail!("Rerun Viewer `{viewer}` did not bind to port {PORT}");
        }
    }

    let url = format!("rerun+http://127.0.0.1:{PORT}/proxy");
    let recording = RecordingStreamBuilder::new("talos_viz")
        .connect_grpc_opts(url)
        .map_err(|error| anyhow!("failed to connect to Rerun Viewer: {error}"))?;
    println!("talos_viz: connected to Rerun Viewer on port {PORT}");
    Ok(recording)
}

fn port_open(addr: SocketAddr) -> bool {
    TcpStream::connect_timeout(&addr, Duration::from_millis(200)).is_ok()
}

fn timeline_ms(start: &OnceLock<u64>, timestamp_ns: u64) -> i64 {
    let first = *start.get_or_init(|| timestamp_ns);
    (timestamp_ns.saturating_sub(first) / 1_000_000) as i64
}

fn log_imu(recording: &RecordingStream, start: &OnceLock<u64>, msg: &ImuMsg) {
    recording.set_time_sequence("time_ms", timeline_ms(start, msg.header.timestamp_ns));
    for path in IMU_PATHS {
        let value = match path {
            "imu/accel/x" => msg.accel[0],
            "imu/accel/y" => msg.accel[1],
            "imu/accel/z" => msg.accel[2],
            "imu/gyro/x" => msg.gyro[0],
            "imu/gyro/y" => msg.gyro[1],
            "imu/gyro/z" => msg.gyro[2],
            _ => 0.0,
        };
        if let Err(error) = recording.log(path, &Scalars::single(f64::from(value))) {
            eprintln!("talos_viz: failed to log {path}: {error}");
        }
    }
}

fn log_camera(
    recording: &RecordingStream,
    start: &OnceLock<u64>,
    msg: &Image2448x2048,
    scale: f64,
) {
    let bgr = msg.encoding != Image2448x2048::ENCODING_RGB8;
    let (width, height, pixels) = to_rgb24(&msg.data, msg.width, msg.height, scale, bgr);
    log_image(
        recording,
        start,
        msg.header.timestamp_ns,
        width,
        height,
        pixels,
    );
}

fn log_camera_640(
    recording: &RecordingStream,
    start: &OnceLock<u64>,
    msg: &Image640x480,
    scale: f64,
) {
    // Image640x480 has no encoding field; the Talos convention is RGB8.
    let (width, height, pixels) = to_rgb24(&msg.data, msg.width, msg.height, scale, false);
    log_image(
        recording,
        start,
        msg.header.timestamp_ns,
        width,
        height,
        pixels,
    );
}

fn log_image(
    recording: &RecordingStream,
    start: &OnceLock<u64>,
    timestamp_ns: u64,
    width: u32,
    height: u32,
    pixels: Vec<u8>,
) {
    recording.set_time_sequence("time_ms", timeline_ms(start, timestamp_ns));
    let image = Image::from_rgb24(pixels, [width, height]);
    if let Err(error) = recording.log("camera/front", &image) {
        eprintln!("talos_viz: failed to log camera image: {error}");
    }
}

fn log_lidar(recording: &RecordingStream, start: &OnceLock<u64>, msg: &PointCloud24k) {
    let count = (msg.count as usize).min(PointCloud24k::MAX_POINTS);
    log_points(
        recording,
        start,
        msg.header.timestamp_ns,
        count,
        &msg.points[..count],
    );
}

fn log_lidar_64k(recording: &RecordingStream, start: &OnceLock<u64>, msg: &PointCloud64k) {
    let count = (msg.count as usize).min(PointCloud64k::MAX_POINTS);
    log_points(
        recording,
        start,
        msg.header.timestamp_ns,
        count,
        &msg.points[..count],
    );
}

fn log_points(
    recording: &RecordingStream,
    start: &OnceLock<u64>,
    timestamp_ns: u64,
    count: usize,
    points: &[PointXYZI],
) {
    if count == 0 {
        return;
    }

    let mut z_min = f32::INFINITY;
    let mut z_max = f32::NEG_INFINITY;
    for point in points {
        z_min = z_min.min(point.z);
        z_max = z_max.max(point.z);
    }
    let z_range = (z_max - z_min).max(1.0e-6);

    let mut positions = Vec::with_capacity(count);
    let mut colors = Vec::with_capacity(count);
    for point in points {
        positions.push([point.x, point.y, point.z]);
        let color = turbo(f32::clamp((point.z - z_min) / z_range, 0.0, 1.0));
        colors.push(Color::from_rgb(color[0], color[1], color[2]));
    }

    recording.set_time_sequence("time_ms", timeline_ms(start, timestamp_ns));
    let points = Points3D::new(positions)
        .with_colors(colors)
        .with_radii([0.05]);
    if let Err(error) = recording.log("world/lidar", &points) {
        eprintln!("talos_viz: failed to log lidar cloud: {error}");
    }
}

fn to_rgb24(data: &[u8], width: u32, height: u32, scale: f64, bgr: bool) -> (u32, u32, Vec<u8>) {
    let src_width = width as usize;
    let src_height = height as usize;
    let out_width = ((width as f64 * scale).round() as usize).clamp(1, src_width);
    let out_height = ((height as f64 * scale).round() as usize).clamp(1, src_height);
    let mut rgb = vec![0u8; out_width * out_height * 3];

    if out_width == src_width && out_height == src_height {
        let (destination, _) = rgb.as_chunks_mut::<3>();
        let (source, _) = data.as_chunks::<3>();
        for (dst, src) in destination.iter_mut().zip(source) {
            if bgr {
                dst[0] = src[2];
                dst[1] = src[1];
                dst[2] = src[0];
            } else {
                *dst = *src;
            }
        }
    } else {
        for y in 0..out_height {
            let source_y = ((y as f64 / scale) as usize).min(src_height - 1);
            for x in 0..out_width {
                let source_x = ((x as f64 / scale) as usize).min(src_width - 1);
                let src = (source_y * src_width + source_x) * 3;
                let dst = (y * out_width + x) * 3;
                if bgr {
                    rgb[dst] = data[src + 2];
                    rgb[dst + 1] = data[src + 1];
                    rgb[dst + 2] = data[src];
                } else {
                    rgb[dst] = data[src];
                    rgb[dst + 1] = data[src + 1];
                    rgb[dst + 2] = data[src + 2];
                }
            }
        }
    }

    (out_width as u32, out_height as u32, rgb)
}

/// Google Turbo colormap polynomial approximation, clamped to [0, 1].
fn turbo(t: f32) -> [u8; 3] {
    let t = t.clamp(0.0, 1.0);
    let r = 0.135_721_38 + 4.615_392_5 * t - 42.660_324 * t.powi(2) + 132.131_09 * t.powi(3)
        - 152.942_4 * t.powi(4)
        + 59.286_38 * t.powi(5);
    let g = 0.091_402_61 + 2.194_188_4 * t + 4.842_966_6 * t.powi(2) - 14.185_033 * t.powi(3)
        + 4.277_298_6 * t.powi(4)
        + 2.829_566 * t.powi(5);
    let b = 0.106_673_3 + 12.641_946 * t - 60.582_05 * t.powi(2) + 110.362_77 * t.powi(3)
        - 89.903_11 * t.powi(4)
        + 27.348_25 * t.powi(5);
    [
        (r.clamp(0.0, 1.0) * 255.0).round() as u8,
        (g.clamp(0.0, 1.0) * 255.0).round() as u8,
        (b.clamp(0.0, 1.0) * 255.0).round() as u8,
    ]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn turbo_endpoints_are_in_range() {
        let cold = turbo(0.0);
        assert!(cold.iter().all(|&channel| channel < 60));
        let hot = turbo(1.0);
        assert!(hot[0] > 100);
        assert!(hot[1] < 50);
        assert_eq!(turbo(-1.0), turbo(0.0));
        assert_eq!(turbo(2.0), turbo(1.0));
    }

    #[test]
    fn to_rgb24_full_and_half() {
        let bgr = [10u8, 20, 30, 40, 50, 60, 70, 80, 90, 100, 110, 120];
        let (w, h, rgb) = to_rgb24(&bgr, 2, 2, 1.0, true);
        assert_eq!((w, h), (2, 2));
        assert_eq!(&rgb[..3], &[30, 20, 10]);
        assert_eq!(&rgb[3..6], &[60, 50, 40]);

        let (w, h, rgb) = to_rgb24(&bgr, 2, 2, 0.5, true);
        assert_eq!((w, h), (1, 1));
        assert_eq!(rgb, vec![30, 20, 10]);
    }

    #[test]
    fn to_rgb24_passes_rgb_through_without_swapping() {
        let rgb = [10u8, 20, 30, 40, 50, 60];
        let (w, h, out) = to_rgb24(&rgb, 2, 1, 1.0, false);
        assert_eq!((w, h), (2, 1));
        assert_eq!(out, rgb.to_vec());
    }

    #[test]
    fn scale_range_validation() {
        assert!(parse_scale("0.5").is_ok());
        assert!(parse_scale("0").is_err());
        assert!(parse_scale("1.5").is_err());
        assert!(parse_scale("nan").is_err());
    }
}
