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

use std::cell::{Cell, RefCell};
use std::collections::{HashMap, VecDeque};
use std::net::{SocketAddr, TcpStream};
use std::os::unix::process::CommandExt;
use std::path::PathBuf;
use std::process::{Command, Stdio};
use std::rc::Rc;
use std::sync::{Arc, OnceLock};
use std::time::{Duration, Instant};

use anyhow::{anyhow, bail, Context, Result};
use talos_core::imu::{self, ImuFrame};
use talos_core::{payload_type_name, Node, Qos};
use talos_msgs::{
    BBox2DArray128, BBox3DArray128, Image2448x2048, Image640x480, ImuMsg, PointCloud24k,
    PointCloud64k, PointXYZI, TrackedObject3D, TrackedObjectArray128,
};

use rerun::{
    Angle, Arrows3D, Boxes2D, Boxes3D, Color, FillMode, Image, LineStrips3D, Points3D,
    RecordingStream, RecordingStreamBuilder, RotationAxisAngle, Scalars,
};

const IMU_TOPIC: &str = "/sensor/imu";
const CAMERA_TOPIC: &str = "/sensor/cam_front";
const LIDAR_TOPIC: &str = "/sensor/lidar";
const GROUND_TOPIC: &str = "/perception/ground";
const OBSTACLES_TOPIC: &str = "/perception/obstacles";
const BBOXES_TOPIC: &str = "/perception/bboxes";
const TRACKS_TOPIC: &str = "/perception/tracks";
const BBOXES_2D_TOPIC: &str = "/perception/bboxes_2d";

const COCO_NAMES: [&str; 80] = [
    "person",
    "bicycle",
    "car",
    "motorcycle",
    "airplane",
    "bus",
    "train",
    "truck",
    "boat",
    "traffic light",
    "fire hydrant",
    "stop sign",
    "parking meter",
    "bench",
    "bird",
    "cat",
    "dog",
    "horse",
    "sheep",
    "cow",
    "elephant",
    "bear",
    "zebra",
    "giraffe",
    "backpack",
    "umbrella",
    "handbag",
    "tie",
    "suitcase",
    "frisbee",
    "skis",
    "snowboard",
    "sports ball",
    "kite",
    "baseball bat",
    "baseball glove",
    "skateboard",
    "surfboard",
    "tennis racket",
    "bottle",
    "wine glass",
    "cup",
    "fork",
    "knife",
    "spoon",
    "bowl",
    "banana",
    "apple",
    "sandwich",
    "orange",
    "broccoli",
    "carrot",
    "hot dog",
    "pizza",
    "donut",
    "cake",
    "chair",
    "couch",
    "potted plant",
    "bed",
    "dining table",
    "toilet",
    "tv",
    "laptop",
    "mouse",
    "remote",
    "keyboard",
    "cell phone",
    "microwave",
    "oven",
    "toaster",
    "sink",
    "refrigerator",
    "book",
    "clock",
    "vase",
    "scissors",
    "teddy bear",
    "hair drier",
    "toothbrush",
];

const IMU_PATHS: [&str; 6] = [
    "imu/accel/x",
    "imu/accel/y",
    "imu/accel/z",
    "imu/gyro/x",
    "imu/gyro/y",
    "imu/gyro/z",
];

const USAGE: &str = "\
Usage: talos_viz [--rrd <path>] [--connect <addr>] [--img-scale <scale>] [--imu-frame <lidar|optical>]

Options:
  --rrd <path>        write a Rerun .rrd file instead of opening a Viewer
  --connect <addr>    connect to an existing Viewer, e.g. 127.0.0.1:9876
  --img-scale <scale> camera downsample factor, 0.1..=1.0 (default: 1.0)
  --imu-frame <name>  lidar | optical (default: lidar)
  -h, --help          print this help

If the Viewer cannot be spawned, the node writes talos_viz_fallback.rrd.
Install a matching Viewer with:
  cargo install rerun-cli --version 0.28.2 --locked
";

struct Options {
    rrd: Option<PathBuf>,
    connect: Option<String>,
    img_scale: f64,
    imu_frame: ImuFrame,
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
    let mut connect = None;
    let mut img_scale = 1.0f64;
    let mut imu_frame = ImuFrame::Lidar;
    let mut args = args;

    while let Some(arg) = args.next() {
        if arg == "--rrd" {
            rrd = Some(PathBuf::from(
                args.next().context("`--rrd` requires a path")?,
            ));
        } else if let Some(value) = arg.strip_prefix("--rrd=") {
            rrd = Some(PathBuf::from(value));
        } else if arg == "--connect" {
            connect = Some(args.next().context("`--connect` requires an address")?);
        } else if let Some(value) = arg.strip_prefix("--connect=") {
            connect = Some(value.to_owned());
        } else if arg == "--img-scale" {
            img_scale = parse_scale(&args.next().context("`--img-scale` requires a value")?)?;
        } else if arg == "--imu-frame" {
            let value = args
                .next()
                .context("`--imu-frame` requires lidar or optical")?;
            imu_frame = ImuFrame::parse(&value).context("invalid IMU frame")?;
        } else if let Some(value) = arg.strip_prefix("--imu-frame=") {
            imu_frame = ImuFrame::parse(value).context("invalid IMU frame")?;
        } else if let Some(value) = arg.strip_prefix("--img-scale=") {
            img_scale = parse_scale(value)?;
        } else if arg == "-h" || arg == "--help" {
            return Ok(None);
        } else {
            bail!("unexpected argument `{arg}`");
        }
    }

    if rrd.is_some() && connect.is_some() {
        bail!("`--rrd` and `--connect` are mutually exclusive");
    }

    Ok(Some(Options {
        rrd,
        connect,
        img_scale,
        imu_frame,
    }))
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
    let ego_state = Rc::new(RefCell::new(EgoState::new(options.imu_frame)));
    let ego_yaw = Rc::new(Cell::new(0.0f32));
    let imu_ego = Rc::clone(&ego_state);
    let imu_yaw = Rc::clone(&ego_yaw);
    node.create_subscriber::<ImuMsg, _>(IMU_TOPIC, Qos::Sensor, move |msg: &ImuMsg| {
        log_imu(&imu_rec, &imu_start, msg, &imu_ego, &imu_yaw);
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

    let obstacles_rec = recording.clone();
    let obstacles_start = Arc::clone(&start_ns);
    match wait_for_payload(OBSTACLES_TOPIC, Duration::from_secs(5)) {
        Some(name) if name == "talos_msgs/PointCloud64k" => {
            node.create_subscriber::<PointCloud64k, _>(
                OBSTACLES_TOPIC,
                Qos::Sensor,
                move |msg: &PointCloud64k| {
                    log_obstacles(&obstacles_rec, &obstacles_start, msg);
                },
            )
            .map_err(|error| anyhow!("failed to subscribe to {OBSTACLES_TOPIC}: {error}"))?;
            subscribed.push(format!("{OBSTACLES_TOPIC} ({name})"));
        }
        Some(name) => bail!("unsupported obstacle payload type `{name}` on {OBSTACLES_TOPIC}"),
        None => {
            println!("talos_viz: no active publisher on {OBSTACLES_TOPIC}; skipping obstacles")
        }
    }

    let ground_rec = recording.clone();
    let ground_start = Arc::clone(&start_ns);
    match wait_for_payload(GROUND_TOPIC, Duration::from_secs(5)) {
        Some(name) if name == "talos_msgs/PointCloud64k" => {
            node.create_subscriber::<PointCloud64k, _>(
                GROUND_TOPIC,
                Qos::Sensor,
                move |msg: &PointCloud64k| {
                    log_ground(&ground_rec, &ground_start, msg);
                },
            )
            .map_err(|error| anyhow!("failed to subscribe to {GROUND_TOPIC}: {error}"))?;
            subscribed.push(format!("{GROUND_TOPIC} ({name})"));
        }
        Some(name) => bail!("unsupported ground payload type `{name}` on {GROUND_TOPIC}"),
        None => println!("talos_viz: no active publisher on {GROUND_TOPIC}; skipping ground"),
    }

    let bboxes_rec = recording.clone();
    let bboxes_start = Arc::clone(&start_ns);
    match wait_for_payload(BBOXES_TOPIC, Duration::from_secs(5)) {
        Some(name) if name == "talos_msgs/BBox3DArray128" => {
            node.create_subscriber::<BBox3DArray128, _>(
                BBOXES_TOPIC,
                Qos::Sensor,
                move |msg: &BBox3DArray128| {
                    log_bboxes(&bboxes_rec, &bboxes_start, msg);
                },
            )
            .map_err(|error| anyhow!("failed to subscribe to {BBOXES_TOPIC}: {error}"))?;
            subscribed.push(format!("{BBOXES_TOPIC} ({name})"));
        }
        Some(name) => bail!("unsupported bbox payload type `{name}` on {BBOXES_TOPIC}"),
        None => println!("talos_viz: no active publisher on {BBOXES_TOPIC}; skipping bboxes"),
    }

    let tracks_rec = recording.clone();
    let tracks_start = Arc::clone(&start_ns);
    let mut track_history = TrackHistory::new();
    let tracks_yaw = Rc::clone(&ego_yaw);
    match wait_for_payload(TRACKS_TOPIC, Duration::from_secs(5)) {
        Some(name) if name == "talos_msgs/TrackedObjectArray128" => {
            node.create_subscriber::<TrackedObjectArray128, _>(
                TRACKS_TOPIC,
                Qos::Sensor,
                move |msg: &TrackedObjectArray128| {
                    log_tracks(
                        &tracks_rec,
                        &tracks_start,
                        &mut track_history,
                        msg,
                        tracks_yaw.get(),
                    );
                },
            )
            .map_err(|error| anyhow!("failed to subscribe to {TRACKS_TOPIC}: {error}"))?;
            subscribed.push(format!("{TRACKS_TOPIC} ({name})"));
        }
        Some(name) => bail!("unsupported track payload type `{name}` on {TRACKS_TOPIC}"),
        None => println!("talos_viz: no active publisher on {TRACKS_TOPIC}; skipping tracks"),
    }

    let boxes2d_rec = recording.clone();
    let boxes2d_start = Arc::clone(&start_ns);
    let boxes2d_scale = img_scale;
    match wait_for_payload(BBOXES_2D_TOPIC, Duration::from_secs(5)) {
        Some(name) if name == "talos_msgs/BBox2DArray128" => {
            node.create_subscriber::<BBox2DArray128, _>(
                BBOXES_2D_TOPIC,
                Qos::Sensor,
                move |msg: &BBox2DArray128| {
                    log_boxes_2d(&boxes2d_rec, &boxes2d_start, msg, boxes2d_scale);
                },
            )
            .map_err(|error| anyhow!("failed to subscribe to {BBOXES_2D_TOPIC}: {error}"))?;
            subscribed.push(format!("{BBOXES_2D_TOPIC} ({name})"));
        }
        Some(name) => bail!("unsupported 2D box payload type `{name}` on {BBOXES_2D_TOPIC}"),
        None => println!("talos_viz: no active publisher on {BBOXES_2D_TOPIC}; skipping 2D boxes"),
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

    if let Some(addr) = &options.connect {
        let url = viewer_url(addr);
        let recording = RecordingStreamBuilder::new("talos_viz")
            .connect_grpc_opts(url.clone())
            .map_err(|error| anyhow!("failed to connect to Rerun Viewer at `{url}`: {error}"))?;
        println!("talos_viz: connected to Rerun Viewer at {url}");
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

fn viewer_url(addr: &str) -> String {
    let addr = addr.trim().trim_end_matches('/');
    if addr.starts_with("rerun://")
        || addr.starts_with("rerun+http://")
        || addr.starts_with("rerun+https://")
    {
        if addr.ends_with("/proxy") {
            addr.to_owned()
        } else {
            format!("{addr}/proxy")
        }
    } else {
        format!("rerun+http://{addr}/proxy")
    }
}

fn port_open(addr: SocketAddr) -> bool {
    TcpStream::connect_timeout(&addr, Duration::from_millis(200)).is_ok()
}

fn timeline_ms(start: &OnceLock<u64>, timestamp_ns: u64) -> i64 {
    let first = *start.get_or_init(|| timestamp_ns);
    (timestamp_ns.saturating_sub(first) / 1_000_000) as i64
}

struct EgoState {
    last_timestamp_ns: u64,
    frame: ImuFrame,
    orientation: [f32; 4],
}

impl EgoState {
    fn new(frame: ImuFrame) -> Self {
        Self {
            last_timestamp_ns: 0,
            frame,
            orientation: [0.0, 0.0, 0.0, 1.0],
        }
    }

    fn update(&mut self, msg: &ImuMsg) -> [f32; 4] {
        let supplied = msg.orientation;
        if imu::valid_quaternion(supplied) {
            self.orientation = imu::quat_to_lidar(self.frame, supplied);
        } else if self.last_timestamp_ns != 0 {
            let accel = imu::linear_acceleration(self.frame, msg.accel);
            let accel_valid = accel[0] * accel[0] + accel[1] * accel[1] + accel[2] * accel[2] > 1.0;
            if accel_valid {
                let dt = (msg
                    .header
                    .timestamp_ns
                    .saturating_sub(self.last_timestamp_ns) as f32
                    / 1.0e9)
                    .clamp(0.0, 0.1);
                let gyro = imu::angular_velocity(self.frame, msg.gyro);
                self.orientation = imu::integrate_right(self.orientation, gyro, dt);
            }
        }
        self.last_timestamp_ns = msg.header.timestamp_ns;
        self.orientation
    }
}

fn log_imu(
    recording: &RecordingStream,
    start: &OnceLock<u64>,
    msg: &ImuMsg,
    ego_state: &Rc<RefCell<EgoState>>,
    ego_yaw: &Rc<Cell<f32>>,
) {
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

    let orientation = ego_state.borrow_mut().update(msg);
    ego_yaw.set(imu::yaw(orientation));
    log_ego(recording, start, msg.header.timestamp_ns, orientation);
}

fn log_ego(
    recording: &RecordingStream,
    start: &OnceLock<u64>,
    timestamp_ns: u64,
    orientation: [f32; 4],
) {
    recording.set_time_sequence("time_ms", timeline_ms(start, timestamp_ns));
    let body = Boxes3D::update_fields()
        .with_centers([[0.0, 0.0, 0.55]])
        .with_half_sizes([[0.7, 0.45, 0.3]])
        .with_quaternions([orientation])
        .with_colors([Color::from_rgb(235, 240, 245)])
        .with_labels(["ego"])
        .with_show_labels(true)
        .with_radii([0.02])
        .with_fill_mode(FillMode::MajorWireframe);
    if let Err(error) = recording.log("world/ego/body", &body) {
        eprintln!("talos_viz: failed to log ego body: {error}");
    }

    let forward = imu::rotate_vector(orientation, [1.4, 0.0, 0.0]);
    let heading = Arrows3D::update_fields()
        .with_origins([[0.0, 0.0, 0.8]])
        .with_vectors([forward])
        .with_colors([Color::from_rgb(255, 40, 40)])
        .with_radii([0.08])
        .with_labels(["forward +X"]);
    if let Err(error) = recording.log("world/ego/heading", &heading) {
        eprintln!("talos_viz: failed to log ego heading: {error}");
    }

    let axes = [
        ([1.2, 0.0, 0.0], Color::from_rgb(255, 60, 60)),
        ([0.0, 1.2, 0.0], Color::from_rgb(60, 255, 60)),
        ([0.0, 0.0, 1.2], Color::from_rgb(60, 120, 255)),
    ];
    let mut strips = Vec::with_capacity(3);
    let mut colors = Vec::with_capacity(3);
    for (vector, color) in axes {
        strips.push(vec![
            [0.0, 0.0, 0.0],
            imu::rotate_vector(orientation, vector),
        ]);
        colors.push(color);
    }
    let lines = LineStrips3D::new(strips)
        .with_colors(colors)
        .with_radii([0.02]);
    if let Err(error) = recording.log("world/ego/axes", &lines) {
        eprintln!("talos_viz: failed to log ego axes: {error}");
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
        "world/lidar",
        PointStyle::Raw,
    );
}

#[derive(Clone, Copy)]
enum PointStyle {
    Raw,
    Ground,
    Obstacle,
}

fn log_lidar_64k(recording: &RecordingStream, start: &OnceLock<u64>, msg: &PointCloud64k) {
    let count = (msg.count as usize).min(PointCloud64k::MAX_POINTS);
    log_points(
        recording,
        start,
        msg.header.timestamp_ns,
        count,
        &msg.points[..count],
        "world/lidar",
        PointStyle::Raw,
    );
}

fn log_ground(recording: &RecordingStream, start: &OnceLock<u64>, msg: &PointCloud64k) {
    let count = (msg.count as usize).min(PointCloud64k::MAX_POINTS);
    log_points(
        recording,
        start,
        msg.header.timestamp_ns,
        count,
        &msg.points[..count],
        "world/ground",
        PointStyle::Ground,
    );
}

fn log_obstacles(recording: &RecordingStream, start: &OnceLock<u64>, msg: &PointCloud64k) {
    let count = (msg.count as usize).min(PointCloud64k::MAX_POINTS);
    log_points(
        recording,
        start,
        msg.header.timestamp_ns,
        count,
        &msg.points[..count],
        "world/obstacles",
        PointStyle::Obstacle,
    );
}

fn log_points(
    recording: &RecordingStream,
    start: &OnceLock<u64>,
    timestamp_ns: u64,
    count: usize,
    points: &[PointXYZI],
    entity: &str,
    style: PointStyle,
) {
    recording.set_time_sequence("time_ms", timeline_ms(start, timestamp_ns));
    if count == 0 {
        let _ = recording.log(entity, &Points3D::clear_fields());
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
        let level = f32::clamp((point.z - z_min) / z_range, 0.0, 1.0);
        let color = match style {
            PointStyle::Obstacle => Color::from_rgb(255, (70.0 + 150.0 * level) as u8, 20),
            PointStyle::Ground => {
                // Low-saturation blue-grey/cyan for ground.
                Color::from_rgb(
                    (55.0 + 35.0 * level) as u8,
                    (95.0 + 55.0 * level) as u8,
                    (115.0 + 65.0 * level) as u8,
                )
            }
            PointStyle::Raw => {
                let shade = (55.0 + 85.0 * level) as u8;
                Color::from_rgb(shade, shade, shade)
            }
        };
        colors.push(color);
    }

    let radius = match style {
        PointStyle::Obstacle => 0.06,
        PointStyle::Ground | PointStyle::Raw => 0.025,
    };
    let points = Points3D::new(positions)
        .with_colors(colors)
        .with_radii([radius]);
    if let Err(error) = recording.log(entity, &points) {
        eprintln!("talos_viz: failed to log {entity}: {error}");
    }
}

fn log_bboxes(recording: &RecordingStream, start: &OnceLock<u64>, msg: &BBox3DArray128) {
    let count = (msg.count as usize).min(BBox3DArray128::MAX_BOXES);
    recording.set_time_sequence("time_ms", timeline_ms(start, msg.header.timestamp_ns));
    if count == 0 {
        let _ = recording.log("world/bboxes", &Boxes3D::clear_fields());
        return;
    }

    let mut centers = Vec::with_capacity(count);
    let mut half_sizes = Vec::with_capacity(count);
    let mut colors = Vec::with_capacity(count);
    for bbox in &msg.boxes[..count] {
        centers.push(bbox.center);
        half_sizes.push([bbox.size[0] * 0.5, bbox.size[1] * 0.5, bbox.size[2] * 0.5]);
        colors.push(if bbox.class_id == 0 {
            Color::from_rgb(0, 255, 120)
        } else {
            Color::from_rgb(255, 210, 0)
        });
    }

    let boxes = Boxes3D::update_fields()
        .with_centers(centers)
        .with_half_sizes(half_sizes)
        .with_colors(colors)
        .with_radii([0.05])
        .with_fill_mode(FillMode::MajorWireframe);

    if let Err(error) = recording.log("world/bboxes", &boxes) {
        eprintln!("talos_viz: failed to log bboxes: {error}");
    }
}

const TRACK_TRAIL_LEN: usize = 30;

struct TrackTrail {
    points: VecDeque<[f32; 3]>,
    last_frame: u64,
}

struct TrackHistory {
    trails: HashMap<u32, TrackTrail>,
    frame: u64,
    last_yaw: f32,
}

impl TrackHistory {
    fn new() -> Self {
        Self {
            trails: HashMap::new(),
            frame: 0,
            last_yaw: 0.0,
        }
    }

    fn clear(&mut self) {
        self.trails.clear();
    }

    /// Keeps the trail in the current lidar frame. Incoming centres are already local;
    /// only the incremental yaw between tracking frames is applied to older points.
    fn update(&mut self, objects: &[TrackedObject3D], yaw: f32) -> Vec<Vec<[f32; 3]>> {
        self.frame += 1;
        let frame = self.frame;
        let delta = wrap_pi(yaw - self.last_yaw);
        self.last_yaw = yaw;
        if delta.abs() > 1.0e-6 {
            let (sin_delta, cos_delta) = (-delta).sin_cos();
            for trail in self.trails.values_mut() {
                for point in &mut trail.points {
                    let x = point[0];
                    let y = point[1];
                    point[0] = cos_delta * x - sin_delta * y;
                    point[1] = sin_delta * x + cos_delta * y;
                }
            }
        }

        for object in objects {
            let trail = self
                .trails
                .entry(object.track_id)
                .or_insert_with(|| TrackTrail {
                    points: VecDeque::with_capacity(TRACK_TRAIL_LEN),
                    last_frame: frame,
                });
            trail.last_frame = frame;
            if trail.points.len() == TRACK_TRAIL_LEN {
                trail.points.pop_front();
            }
            trail.points.push_back(object.bbox.center);
        }

        self.trails
            .retain(|_, trail| frame.saturating_sub(trail.last_frame) <= TRACK_TRAIL_LEN as u64);

        self.trails
            .values()
            .filter(|trail| trail.points.len() >= 2)
            .map(|trail| trail.points.iter().copied().collect())
            .collect()
    }
}

fn wrap_pi(angle: f32) -> f32 {
    let mut wrapped = angle;
    while wrapped > std::f32::consts::PI {
        wrapped -= 2.0 * std::f32::consts::PI;
    }
    while wrapped < -std::f32::consts::PI {
        wrapped += 2.0 * std::f32::consts::PI;
    }
    wrapped
}

fn track_color(track_id: u32) -> Color {
    const PALETTE: [[u8; 3]; 8] = [
        [80, 200, 255],
        [255, 170, 60],
        [140, 255, 120],
        [255, 120, 200],
        [200, 160, 255],
        [255, 230, 90],
        [90, 255, 220],
        [255, 120, 120],
    ];
    let color = PALETTE[track_id as usize % PALETTE.len()];
    Color::from_rgb(color[0], color[1], color[2])
}

fn log_tracks(
    recording: &RecordingStream,
    start: &OnceLock<u64>,
    history: &mut TrackHistory,
    msg: &TrackedObjectArray128,
    yaw: f32,
) {
    let count = (msg.count as usize).min(TrackedObjectArray128::MAX_OBJECTS);
    recording.set_time_sequence("time_ms", timeline_ms(start, msg.header.timestamp_ns));
    if count == 0 {
        history.clear();
        let _ = recording.log("world/tracks/boxes", &Boxes3D::clear_fields());
        let _ = recording.log("world/tracks/velocities", &Arrows3D::clear_fields());
        let _ = recording.log("world/tracks/trajectories", &LineStrips3D::clear_fields());
        return;
    }
    let objects = &msg.objects[..count];

    let mut centers = Vec::with_capacity(count);
    let mut half_sizes = Vec::with_capacity(count);
    let mut colors = Vec::with_capacity(count);
    let mut labels = Vec::with_capacity(count);
    let mut rotations = Vec::with_capacity(count);
    for object in objects {
        centers.push(object.bbox.center);
        rotations.push(RotationAxisAngle::new(
            [0.0, 0.0, 1.0],
            Angle::from_radians(object.bbox.yaw),
        ));
        half_sizes.push([
            object.bbox.size[0] * 0.5,
            object.bbox.size[1] * 0.5,
            object.bbox.size[2] * 0.5,
        ]);
        colors.push(track_color(object.track_id));
        let speed = (object.velocity[0] * object.velocity[0]
            + object.velocity[1] * object.velocity[1]
            + object.velocity[2] * object.velocity[2])
            .sqrt();
        labels.push(format!("ID:{} {speed:.1}m/s", object.track_id));
    }

    let boxes = Boxes3D::update_fields()
        .with_centers(centers)
        .with_half_sizes(half_sizes)
        .with_colors(colors)
        .with_labels(labels)
        .with_rotation_axis_angles(rotations)
        .with_show_labels(true)
        .with_radii([0.04])
        .with_fill_mode(FillMode::MajorWireframe);
    if let Err(error) = recording.log("world/tracks/boxes", &boxes) {
        eprintln!("talos_viz: failed to log tracked boxes: {error}");
    }

    let mut origins = Vec::new();
    let mut vectors = Vec::new();
    let mut arrow_colors = Vec::new();
    for object in objects {
        let speed = (object.velocity[0] * object.velocity[0]
            + object.velocity[1] * object.velocity[1]
            + object.velocity[2] * object.velocity[2])
            .sqrt();
        if speed < 0.2 {
            continue;
        }
        origins.push(object.bbox.center);
        vectors.push([
            object.velocity[0] * 0.5,
            object.velocity[1] * 0.5,
            object.velocity[2] * 0.5,
        ]);
        arrow_colors.push(track_color(object.track_id));
    }
    if vectors.is_empty() {
        let _ = recording.log("world/tracks/velocities", &Arrows3D::clear_fields());
    } else {
        let arrows = Arrows3D::update_fields()
            .with_origins(origins)
            .with_vectors(vectors)
            .with_colors(arrow_colors)
            .with_radii([0.04]);
        if let Err(error) = recording.log("world/tracks/velocities", &arrows) {
            eprintln!("talos_viz: failed to log track velocities: {error}");
        }
    }

    let strips = history.update(objects, yaw);
    if strips.is_empty() {
        let _ = recording.log("world/tracks/trajectories", &LineStrips3D::clear_fields());
    } else {
        let line_colors = strips
            .iter()
            .map(|_| Color::from_rgb(90, 220, 255))
            .collect::<Vec<_>>();
        let lines = LineStrips3D::new(strips)
            .with_colors(line_colors)
            .with_radii([0.02]);
        if let Err(error) = recording.log("world/tracks/trajectories", &lines) {
            eprintln!("talos_viz: failed to log track trajectories: {error}");
        }
    }
}

fn coco_name(class_id: u32) -> &'static str {
    COCO_NAMES
        .get(class_id as usize)
        .copied()
        .unwrap_or("object")
}

fn class_color(class_id: u32) -> Color {
    const PALETTE: [[u8; 3]; 10] = [
        [80, 220, 120],
        [80, 180, 255],
        [255, 170, 60],
        [255, 120, 200],
        [200, 160, 255],
        [255, 230, 90],
        [90, 255, 220],
        [255, 120, 120],
        [170, 220, 120],
        [120, 200, 255],
    ];
    let color = PALETTE[class_id as usize % PALETTE.len()];
    Color::from_rgb(color[0], color[1], color[2])
}

fn log_boxes_2d(
    recording: &RecordingStream,
    start: &OnceLock<u64>,
    msg: &BBox2DArray128,
    scale: f64,
) {
    let count = (msg.count as usize).min(BBox2DArray128::MAX_BOXES);
    recording.set_time_sequence("time_ms", timeline_ms(start, msg.header.timestamp_ns));
    if count == 0 {
        let _ = recording.log("camera/front/bboxes_2d", &Boxes2D::clear_fields());
        return;
    }

    let scale = scale as f32;
    let mut centers = Vec::with_capacity(count);
    let mut half_sizes = Vec::with_capacity(count);
    let mut colors = Vec::with_capacity(count);
    let mut labels = Vec::with_capacity(count);
    for bbox in &msg.boxes[..count] {
        centers.push([
            (bbox.x1 + bbox.x2) * 0.5 * scale,
            (bbox.y1 + bbox.y2) * 0.5 * scale,
        ]);
        half_sizes.push([
            (bbox.x2 - bbox.x1).max(0.0) * 0.5 * scale,
            (bbox.y2 - bbox.y1).max(0.0) * 0.5 * scale,
        ]);
        colors.push(class_color(bbox.class_id));
        labels.push(format!("{} {:.2}", coco_name(bbox.class_id), bbox.score));
    }

    let boxes = Boxes2D::update_fields()
        .with_centers(centers)
        .with_half_sizes(half_sizes)
        .with_colors(colors)
        .with_labels(labels)
        .with_show_labels(true)
        .with_radii([0.5]);
    if let Err(error) = recording.log("camera/front/bboxes_2d", &boxes) {
        eprintln!("talos_viz: failed to log 2D boxes: {error}");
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

#[cfg(test)]
mod tests {
    use super::*;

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
    fn invalid_imu_quaternion_keeps_heading() {
        let mut state = EgoState::new(ImuFrame::Lidar);
        state.orientation = imu::integrate_right([0.0, 0.0, 0.0, 1.0], [0.0, 0.0, 0.2], 1.0);
        state.last_timestamp_ns = 1_000_000_000;
        let msg = ImuMsg {
            header: talos_msgs::MsgHeader {
                seq: 0,
                timestamp_ns: 1_100_000_000,
            },
            accel: [0.0, 0.0, 9.81],
            gyro: [0.0, 0.0, 0.0],
            orientation: [f32::INFINITY, 0.0, 0.0, 1.0],
        };
        let q = state.update(&msg);
        assert!((imu::yaw(q) - 0.2).abs() < 1.0e-4);
    }

    #[test]
    fn trajectory_uses_incremental_yaw_between_tracking_frames() {
        fn object(x: f32, y: f32) -> TrackedObject3D {
            TrackedObject3D {
                track_id: 7,
                bbox: talos_msgs::BBox3D {
                    center: [x, y, 0.0],
                    size: [1.0, 1.0, 1.0],
                    yaw: 0.0,
                    point_count: 10,
                    class_id: 0,
                },
                velocity: [0.0; 3],
                age: 1,
                hits: 1,
            }
        }
        let mut history = TrackHistory::new();
        history.update(&[object(10.0, 0.0)], 0.0);
        let trails = history.update(&[object(0.0, 10.0)], std::f32::consts::FRAC_PI_2);
        assert_eq!(trails.len(), 1);
        let trail = &trails[0];
        assert!((trail[0][0]).abs() < 1.0e-4);
        assert!((trail[0][1] + 10.0).abs() < 1.0e-4);
        assert!((trail[1][0]).abs() < 1.0e-4);
        assert!((trail[1][1] - 10.0).abs() < 1.0e-4);
    }

    #[test]
    fn scale_range_validation() {
        assert!(parse_scale("0.5").is_ok());
        assert!(parse_scale("0").is_err());
        assert!(parse_scale("1.5").is_err());
        assert!(parse_scale("nan").is_err());
    }
}
