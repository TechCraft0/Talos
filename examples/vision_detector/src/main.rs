//! 2D vision detector for Talos.
//!
//! Supports YOLOv8 (`--arch yolo`) and RF-DETR (`--arch rfdetr`), with optional CUDA
//! execution through a dynamically loaded ONNX Runtime GPU library (`--device cuda`).
//! The RF-DETR path is tuned for `rfdetr-medium.onnx`: `[1, 3, 576, 576]` input, direct
//! resize + ImageNet normalization, and `dets`/`labels` outputs with no NMS.

use std::cell::RefCell;
use std::path::{Path, PathBuf};
use std::ptr;
use std::rc::Rc;
use std::time::Duration;

use anyhow::{anyhow, bail, Result};
use ort::ep::CUDA;
use ort::session::Session;
use ort::value::TensorRef;
use talos_core::{payload_type_name, Node, Publisher, Qos};
use talos_msgs::{BBox2D, BBox2DArray128, Image2448x2048, Image640x480, MsgHeader};

const CAMERA_TOPIC: &str = "/sensor/cam_front";
const BBOXES_TOPIC: &str = "/perception/bboxes_2d";

const MAX_DETECTIONS: usize = 128;
const MAX_YOLO_ANCHORS: usize = 8400;
const MAX_RF_QUERIES: usize = 300;

const YOLO_INPUT_SIZE: usize = 640;
const RF_INPUT_SIZE: usize = 576;
const DEFAULT_MODEL: &str = "data/models/yolov8n.onnx";
const CPU_ORT_LIB: &str = "data/onnxruntime/lib/libonnxruntime.so";
const GPU_ORT_LIB: &str = "data/ort-gpu/lib/libonnxruntime.so";

const PAD_VALUE: f32 = 114.0 / 255.0;
const IMAGENET_MEAN: [f32; 3] = [0.485, 0.456, 0.406];
const IMAGENET_STD: [f32; 3] = [0.229, 0.224, 0.225];

/// COCO category IDs in the order used by the 80-class COCO label space.
/// RF-DETR emits 91 logits: index 0 is background, indices 1..=90 are COCO category IDs.
const COCO80_CATEGORY_IDS: [u8; 80] = [
    1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22, 23, 24, 25, 27, 28,
    31, 32, 33, 34, 35, 36, 37, 38, 39, 40, 41, 42, 43, 44, 46, 47, 48, 49, 50, 51, 52, 53, 54, 55,
    56, 57, 58, 59, 60, 61, 62, 63, 64, 65, 67, 70, 72, 73, 74, 75, 76, 77, 78, 79, 80, 81, 82, 84,
    85, 86, 87, 88, 89, 90,
];

const USAGE: &str = "\
Usage: vision_detector [options]

Options:
  --model <path>    ONNX model (default: data/models/yolov8n.onnx)
  --arch <name>     yolo | rfdetr (default: yolo)
  --device <name>   auto | cuda | cpu (default: auto, CUDA first)
  --conf <f32>      score threshold (default: 0.35)
  --iou <f32>       YOLO NMS IoU threshold (default: 0.45)
  -h, --help        print this help

RF-DETR assets and the CUDA runtime are fetched with:
  ./scripts/fetch_vision_assets.sh --gpu";

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Arch {
    Yolo,
    RfDetr,
}

impl Arch {
    fn input_size(self) -> usize {
        match self {
            Self::Yolo => YOLO_INPUT_SIZE,
            Self::RfDetr => RF_INPUT_SIZE,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Device {
    Auto,
    Cuda,
    Cpu,
}

struct Options {
    model: PathBuf,
    arch: Arch,
    device: Device,
    conf: f32,
    iou: f32,
}

fn main() {
    match parse_options(std::env::args().skip(1)) {
        Ok(Some(options)) => {
            if let Err(error) = run(options) {
                eprintln!("vision_detector: {error:#}");
                std::process::exit(1);
            }
        }
        Ok(None) => println!("{USAGE}"),
        Err(error) => {
            eprintln!("vision_detector: {error:#}\n\n{USAGE}");
            std::process::exit(2);
        }
    }
}

fn parse_options(args: impl Iterator<Item = String>) -> Result<Option<Options>> {
    let mut model = PathBuf::from(DEFAULT_MODEL);
    let mut arch = Arch::Yolo;
    let mut device = Device::Auto;
    let mut conf = 0.35f32;
    let mut iou = 0.45f32;
    let mut args = args;

    while let Some(arg) = args.next() {
        match arg.as_str() {
            "--model" => model = PathBuf::from(next_value(&mut args, "--model")?),
            "--arch" => arch = parse_arch(&next_value(&mut args, "--arch")?)?,
            "--device" => device = parse_device(&next_value(&mut args, "--device")?)?,
            "--conf" => conf = parse_unit(&next_value(&mut args, "--conf")?, "--conf")?,
            "--iou" => iou = parse_unit(&next_value(&mut args, "--iou")?, "--iou")?,
            "-h" | "--help" => return Ok(None),
            other => {
                if let Some(value) = other.strip_prefix("--model=") {
                    model = PathBuf::from(value);
                } else if let Some(value) = other.strip_prefix("--arch=") {
                    arch = parse_arch(value)?;
                } else if let Some(value) = other.strip_prefix("--device=") {
                    device = parse_device(value)?;
                } else if let Some(value) = other.strip_prefix("--conf=") {
                    conf = parse_unit(value, "--conf")?;
                } else if let Some(value) = other.strip_prefix("--iou=") {
                    iou = parse_unit(value, "--iou")?;
                } else {
                    bail!("unexpected argument `{other}`");
                }
            }
        }
    }
    Ok(Some(Options {
        model,
        arch,
        device,
        conf,
        iou,
    }))
}

fn next_value(args: &mut impl Iterator<Item = String>, flag: &str) -> Result<String> {
    args.next()
        .ok_or_else(|| anyhow!("`{flag}` requires a value"))
}

fn parse_arch(value: &str) -> Result<Arch> {
    match value {
        "yolo" | "yolov8" => Ok(Arch::Yolo),
        "rfdetr" | "rf-detr" => Ok(Arch::RfDetr),
        other => bail!("unknown architecture `{other}`; expected yolo or rfdetr"),
    }
}

fn parse_device(value: &str) -> Result<Device> {
    match value {
        "auto" => Ok(Device::Auto),
        "cuda" | "gpu" => Ok(Device::Cuda),
        "cpu" => Ok(Device::Cpu),
        other => bail!("unknown device `{other}`; expected auto, cuda or cpu"),
    }
}

fn parse_unit(value: &str, flag: &str) -> Result<f32> {
    let parsed: f32 = value
        .parse()
        .map_err(|_| anyhow!("invalid `{flag}` value `{value}`"))?;
    if !(0.0..=1.0).contains(&parsed) {
        bail!("`{flag}` must be between 0.0 and 1.0");
    }
    Ok(parsed)
}

fn run(options: Options) -> Result<()> {
    if !options.model.is_file() {
        bail!(
            "model `{}` not found; run `./scripts/fetch_vision_assets.sh --gpu` first",
            options.model.display()
        );
    }
    configure_runtime(options.device)?;

    let mut detector = Detector::new(&options.model, options.arch, options.device)?;
    let mut node =
        Node::new("vision_detector").map_err(|error| anyhow!("failed to create node: {error}"))?;
    let publisher = node
        .create_publisher::<BBox2DArray128>(BBOXES_TOPIC, Qos::Sensor)
        .map_err(|error| anyhow!("failed to create {BBOXES_TOPIC} publisher: {error}"))?;

    let stats = Rc::new(RefCell::new(Stats::new(monotonic_now_ns())));
    let timer_stats = Rc::clone(&stats);
    node.create_timer(Duration::from_millis(200), move || {
        timer_stats.borrow_mut().report_window(monotonic_now_ns());
    })
    .map_err(|error| anyhow!("failed to create the stats timer: {error}"))?;

    let camera_kind = wait_for_camera(Duration::from_secs(10))?;
    let conf = options.conf;
    let iou = options.iou;
    let mut sequence = 0u64;
    let callback_stats = Rc::clone(&stats);

    let device_label = detector.device;
    let mut on_frame = move |frame: Frame<'_>| {
        sequence += 1;
        let timings = match detector.process(&frame, conf, iou) {
            Ok(timings) => timings,
            Err(error) => {
                eprintln!("vision_detector: inference failed: {error:#}");
                return;
            }
        };
        if let Err(error) = publish_boxes(
            &publisher,
            frame.timestamp_ns,
            sequence,
            frame.width,
            frame.height,
            &detector.boxes,
            detector.count,
        ) {
            eprintln!("vision_detector: failed to publish boxes: {error:#}");
        }
        callback_stats.borrow_mut().record(
            timings.pre_us,
            timings.infer_us,
            timings.post_us,
            detector.count as u32,
        );
    };

    match camera_kind.as_str() {
        "talos_msgs/Image640x480" => {
            node.create_subscriber::<Image640x480, _>(CAMERA_TOPIC, Qos::Sensor, move |msg| {
                on_frame(Frame {
                    width: msg.width as usize,
                    height: msg.height as usize,
                    data: msg.data.as_slice(),
                    bgr: false,
                    timestamp_ns: msg.header.timestamp_ns,
                });
            })
            .map_err(|error| anyhow!("failed to subscribe to {CAMERA_TOPIC}: {error}"))?;
        }
        "talos_msgs/Image2448x2048" => {
            node.create_subscriber::<Image2448x2048, _>(CAMERA_TOPIC, Qos::Sensor, move |msg| {
                on_frame(Frame {
                    width: msg.width as usize,
                    height: msg.height as usize,
                    data: msg.data.as_slice(),
                    bgr: msg.encoding == Image2448x2048::ENCODING_BGR8,
                    timestamp_ns: msg.header.timestamp_ns,
                });
            })
            .map_err(|error| anyhow!("failed to subscribe to {CAMERA_TOPIC}: {error}"))?;
        }
        other => bail!("unsupported camera payload type `{other}` on {CAMERA_TOPIC}"),
    }

    println!(
        "vision_detector: {CAMERA_TOPIC} ({camera_kind}) -> {BBOXES_TOPIC} \
         arch={:?} device={} input={} conf={conf:.2} iou={iou:.2}",
        options.arch,
        device_label,
        options.arch.input_size()
    );
    let result = node.spin();
    stats.borrow_mut().print_global();
    result.map_err(|error| anyhow!("vision event loop failed: {error}"))
}

fn configure_runtime(device: Device) -> Result<()> {
    if let Ok(path) = std::env::var("ORT_DYLIB_PATH") {
        if Path::new(&path).is_file() {
            return Ok(());
        }
    }
    let gpu = Path::new(GPU_ORT_LIB);
    let cpu = Path::new(CPU_ORT_LIB);
    let path = if matches!(device, Device::Cuda | Device::Auto) && gpu.is_file() {
        gpu
    } else if cpu.is_file() {
        cpu
    } else {
        bail!(
            "ONNX Runtime library not found; run `./scripts/fetch_vision_assets.sh [--gpu]` \
             or set ORT_DYLIB_PATH"
        );
    };
    std::env::set_var("ORT_DYLIB_PATH", path);
    Ok(())
}

fn wait_for_camera(timeout: Duration) -> Result<String> {
    let deadline = std::time::Instant::now() + timeout;
    loop {
        if let Some(kind) = payload_type_name(CAMERA_TOPIC) {
            if kind == "talos_msgs/Image640x480" || kind == "talos_msgs/Image2448x2048" {
                return Ok(kind);
            }
            bail!("unsupported camera payload type `{kind}` on {CAMERA_TOPIC}");
        }
        if std::time::Instant::now() >= deadline {
            bail!("no active camera publisher on {CAMERA_TOPIC}; start bag_player first");
        }
        std::thread::sleep(Duration::from_millis(50));
    }
}

fn publish_boxes(
    publisher: &Publisher<BBox2DArray128>,
    timestamp_ns: u64,
    sequence: u64,
    width: usize,
    height: usize,
    boxes: &[BBox2D; MAX_DETECTIONS],
    count: usize,
) -> Result<()> {
    let mut loaned = publisher
        .loan_uninit()
        .map_err(|error| anyhow!("failed to loan 2D box array: {error}"))?;

    // SAFETY: header/dimensions/count and every used box slot are initialized before
    // `assume_init`; the unused tail is zeroed.
    unsafe {
        let payload = loaned.payload_mut().as_mut_ptr();
        ptr::addr_of_mut!((*payload).header).write(MsgHeader {
            seq: sequence,
            timestamp_ns,
        });
        ptr::addr_of_mut!((*payload).img_width).write(width as u32);
        ptr::addr_of_mut!((*payload).img_height).write(height as u32);
        ptr::addr_of_mut!((*payload).count).write(count as u32);
        let destination = ptr::addr_of_mut!((*payload).boxes).cast::<BBox2D>();
        ptr::write_bytes(destination, 0, MAX_DETECTIONS);
        for (index, bbox) in boxes.iter().enumerate().take(count) {
            destination.add(index).write(*bbox);
        }
    }

    // SAFETY: the payload was fully initialized above.
    let sample = unsafe { loaned.assume_init() };
    sample
        .send()
        .map_err(|error| anyhow!("failed to send 2D box array: {error}"))?;
    Ok(())
}

// ---------------------------------------------------------------------------
// Detector
// ---------------------------------------------------------------------------

struct Frame<'a> {
    width: usize,
    height: usize,
    data: &'a [u8],
    bgr: bool,
    timestamp_ns: u64,
}

#[derive(Clone, Copy, Default)]
struct Detection {
    x1: f32,
    y1: f32,
    x2: f32,
    y2: f32,
    score: f32,
    class_id: u32,
}

struct Timings {
    pre_us: u64,
    infer_us: u64,
    post_us: u64,
}

struct Detector {
    session: Session,
    arch: Arch,
    device: &'static str,
    input: Vec<f32>,
    input_size: usize,
    candidates: Vec<Detection>,
    keep: Vec<bool>,
    boxes: [BBox2D; MAX_DETECTIONS],
    count: usize,
    scale: f32,
    pad_x: f32,
    pad_y: f32,
}

impl Detector {
    fn new(model: &Path, arch: Arch, device: Device) -> Result<Self> {
        let (session, selected) = create_session(model, device)?;
        let input_size = arch.input_size();
        Ok(Self {
            session,
            arch,
            device: selected,
            input: vec![0.0; 3 * input_size * input_size],
            input_size,
            candidates: Vec::with_capacity(MAX_YOLO_ANCHORS.max(MAX_RF_QUERIES)),
            keep: vec![false; MAX_YOLO_ANCHORS.max(MAX_RF_QUERIES)],
            boxes: [BBox2D {
                x1: 0.0,
                y1: 0.0,
                x2: 0.0,
                y2: 0.0,
                score: 0.0,
                class_id: 0,
            }; MAX_DETECTIONS],
            count: 0,
            scale: 1.0,
            pad_x: 0.0,
            pad_y: 0.0,
        })
    }

    fn process(&mut self, frame: &Frame<'_>, conf: f32, iou: f32) -> Result<Timings> {
        if frame.data.len() < frame.width * frame.height * 3 {
            bail!(
                "camera frame has {} bytes, expected at least {}",
                frame.data.len(),
                frame.width * frame.height * 3
            );
        }

        let pre_start = monotonic_now_ns();
        match self.arch {
            Arch::Yolo => self.preprocess_yolo(frame),
            Arch::RfDetr => self.preprocess_rfdetr(frame),
        }
        let pre_us = monotonic_now_ns().saturating_sub(pre_start) / 1_000;

        let (infer_us, post_us) = self.infer_and_postprocess(frame, conf, iou)?;
        Ok(Timings {
            pre_us,
            infer_us,
            post_us,
        })
    }

    fn preprocess_yolo(&mut self, frame: &Frame<'_>) {
        let size = self.input_size;
        let width = frame.width.max(1);
        let height = frame.height.max(1);
        let scale = (size as f32 / width as f32).min(size as f32 / height as f32);
        let resized_width = ((width as f32 * scale).round() as usize).clamp(1, size);
        let resized_height = ((height as f32 * scale).round() as usize).clamp(1, size);
        let pad_x = (size - resized_width) / 2;
        let pad_y = (size - resized_height) / 2;
        self.scale = scale;
        self.pad_x = pad_x as f32;
        self.pad_y = pad_y as f32;

        self.input.fill(PAD_VALUE);
        let plane = size * size;
        let bgr = frame.bgr;
        let source = frame.data;
        for out_y in 0..resized_height {
            let source_y = (out_y as f32 + 0.5) / scale - 0.5;
            let y0 = source_y.floor().clamp(0.0, (height - 1) as f32) as usize;
            let y1 = (y0 + 1).min(height - 1);
            let fy = (source_y - y0 as f32).clamp(0.0, 1.0);
            for out_x in 0..resized_width {
                let source_x = (out_x as f32 + 0.5) / scale - 0.5;
                let x0 = source_x.floor().clamp(0.0, (width - 1) as f32) as usize;
                let x1 = (x0 + 1).min(width - 1);
                let fx = (source_x - x0 as f32).clamp(0.0, 1.0);

                let index00 = (y0 * width + x0) * 3;
                let index10 = (y0 * width + x1) * 3;
                let index01 = (y1 * width + x0) * 3;
                let index11 = (y1 * width + x1) * 3;

                for channel in 0..3 {
                    let source_channel = if bgr { 2 - channel } else { channel };
                    let top = source[index00 + source_channel] as f32 * (1.0 - fx)
                        + source[index10 + source_channel] as f32 * fx;
                    let bottom = source[index01 + source_channel] as f32 * (1.0 - fx)
                        + source[index11 + source_channel] as f32 * fx;
                    let value = (top * (1.0 - fy) + bottom * fy) / 255.0;
                    self.input[channel * plane + (pad_y + out_y) * size + pad_x + out_x] = value;
                }
            }
        }
    }

    fn preprocess_rfdetr(&mut self, frame: &Frame<'_>) {
        let size = self.input_size;
        let width = frame.width.max(1);
        let height = frame.height.max(1);
        let plane = size * size;
        let bgr = frame.bgr;
        let source = frame.data;

        for out_y in 0..size {
            let source_y = (out_y as f32 + 0.5) * height as f32 / size as f32 - 0.5;
            let y0 = source_y.floor().clamp(0.0, (height - 1) as f32) as usize;
            let y1 = (y0 + 1).min(height - 1);
            let fy = (source_y - y0 as f32).clamp(0.0, 1.0);
            for out_x in 0..size {
                let source_x = (out_x as f32 + 0.5) * width as f32 / size as f32 - 0.5;
                let x0 = source_x.floor().clamp(0.0, (width - 1) as f32) as usize;
                let x1 = (x0 + 1).min(width - 1);
                let fx = (source_x - x0 as f32).clamp(0.0, 1.0);

                let index00 = (y0 * width + x0) * 3;
                let index10 = (y0 * width + x1) * 3;
                let index01 = (y1 * width + x0) * 3;
                let index11 = (y1 * width + x1) * 3;

                for channel in 0..3 {
                    let source_channel = if bgr { 2 - channel } else { channel };
                    let top = source[index00 + source_channel] as f32 * (1.0 - fx)
                        + source[index10 + source_channel] as f32 * fx;
                    let bottom = source[index01 + source_channel] as f32 * (1.0 - fx)
                        + source[index11 + source_channel] as f32 * fx;
                    let value = (top * (1.0 - fy) + bottom * fy) / 255.0;
                    let normalized = (value - IMAGENET_MEAN[channel]) / IMAGENET_STD[channel];
                    self.input[channel * plane + out_y * size + out_x] = normalized;
                }
            }
        }
    }

    fn infer_and_postprocess(
        &mut self,
        frame: &Frame<'_>,
        conf: f32,
        iou_threshold: f32,
    ) -> Result<(u64, u64)> {
        let infer_start = monotonic_now_ns();
        let mut candidates = std::mem::take(&mut self.candidates);
        let mut keep = std::mem::take(&mut self.keep);
        candidates.clear();
        let mut infer_us = 0u64;
        let mut post_start = 0u64;

        let result = (|| -> Result<()> {
            let size = self.input_size;
            let tensor =
                TensorRef::from_array_view(([1usize, 3, size, size], self.input.as_slice()))
                    .map_err(|error| anyhow!("failed to create input tensor: {error}"))?;
            let outputs = self
                .session
                .run(ort::inputs![tensor])
                .map_err(|error| anyhow!("ONNX inference failed: {error}"))?;
            infer_us = monotonic_now_ns().saturating_sub(infer_start) / 1_000;
            post_start = monotonic_now_ns();

            match self.arch {
                Arch::Yolo => parse_yolo(
                    &outputs[0],
                    &mut candidates,
                    conf,
                    self.scale,
                    self.pad_x,
                    self.pad_y,
                    frame.width as f32,
                    frame.height as f32,
                    self.input_size as f32,
                )?,
                Arch::RfDetr => parse_rfdetr(
                    &outputs[0],
                    &outputs[1],
                    &mut candidates,
                    conf,
                    frame.width as f32,
                    frame.height as f32,
                )?,
            }
            Ok(())
        })();

        let count = match result {
            Ok(()) => match self.arch {
                Arch::Yolo => nms(&mut candidates, &mut keep, iou_threshold, &mut self.boxes),
                Arch::RfDetr => top_detections(&mut candidates, &mut self.boxes),
            },
            Err(error) => {
                self.candidates = candidates;
                self.keep = keep;
                return Err(error);
            }
        };
        self.candidates = candidates;
        self.keep = keep;
        self.count = count;
        let post_us = monotonic_now_ns().saturating_sub(post_start) / 1_000;
        Ok((infer_us, post_us))
    }
}

fn create_session(model: &Path, device: Device) -> Result<(Session, &'static str)> {
    if matches!(device, Device::Auto | Device::Cuda) {
        let cuda_result = (|| -> ort::Result<Session> {
            let builder = Session::builder()?;
            // `error_on_failure()` is essential: ORT otherwise silently falls back to CPU
            // while the node still claims `device=cuda`.
            let dispatch = CUDA::default().with_device_id(0).build().error_on_failure();
            let builder = builder.with_execution_providers([dispatch])?;
            builder.with_intra_threads(4)?.commit_from_file(model)
        })();
        match cuda_result {
            Ok(session) => return Ok((session, "cuda")),
            Err(error) if device == Device::Cuda => {
                return Err(anyhow!(
                    "CUDA requested but the CUDA execution provider failed to initialize: {error}"
                ));
            }
            Err(error) => {
                eprintln!("vision_detector: CUDA unavailable ({error}); falling back to CPU");
            }
        }
    }

    let session = Session::builder()
        .map_err(|error| anyhow!("failed to create ONNX Runtime session builder: {error}"))?
        .with_intra_threads(4)
        .map_err(|error| anyhow!("failed to set ONNX Runtime threads: {error}"))?
        .commit_from_file(model)
        .map_err(|error| anyhow!("failed to load model `{}`: {error}", model.display()))?;
    Ok((session, "cpu"))
}

#[allow(clippy::too_many_arguments)]
fn parse_yolo(
    output: &ort::value::DynValue,
    candidates: &mut Vec<Detection>,
    conf: f32,
    scale: f32,
    pad_x: f32,
    pad_y: f32,
    image_width: f32,
    image_height: f32,
    input_size: f32,
) -> Result<()> {
    let (shape, data) = output
        .try_extract_tensor::<f32>()
        .map_err(|error| anyhow!("failed to extract YOLO output: {error}"))?;
    if shape.len() != 3 {
        bail!("unexpected YOLO output rank {:?}", shape);
    }
    let channels = shape[1] as usize;
    let anchors = shape[2] as usize;
    if channels < 5 || anchors == 0 || data.len() < channels * anchors {
        bail!("unexpected YOLO output shape {:?}", shape);
    }
    let class_start = if channels == 85 { 5 } else { 4 };
    let objectness_channel = (channels == 85).then_some(4);

    let normalized = data[..4 * anchors]
        .iter()
        .all(|value| value.is_finite() && value.abs() <= 2.0);

    for anchor in 0..anchors {
        let mut best_score = 0.0f32;
        let mut best_class = 0usize;
        for class in class_start..channels {
            let score = data[class * anchors + anchor];
            if score > best_score {
                best_score = score;
                best_class = class - class_start;
            }
        }
        if let Some(objectness) = objectness_channel {
            best_score *= data[objectness * anchors + anchor];
        }
        if best_score < conf {
            continue;
        }

        let Some([x1, y1, x2, y2]) = restore_yolo_box(
            data[anchor],
            data[anchors + anchor],
            data[2 * anchors + anchor],
            data[3 * anchors + anchor],
            normalized,
            input_size,
            scale,
            pad_x,
            pad_y,
            image_width,
            image_height,
        ) else {
            continue;
        };
        candidates.push(Detection {
            x1,
            y1,
            x2,
            y2,
            score: best_score,
            class_id: best_class as u32,
        });
    }
    Ok(())
}

fn parse_rfdetr(
    dets: &ort::value::DynValue,
    labels: &ort::value::DynValue,
    candidates: &mut Vec<Detection>,
    conf: f32,
    image_width: f32,
    image_height: f32,
) -> Result<()> {
    let (dets_shape, boxes) = dets
        .try_extract_tensor::<f32>()
        .map_err(|error| anyhow!("failed to extract RF-DETR dets: {error}"))?;
    let (labels_shape, logits) = labels
        .try_extract_tensor::<f32>()
        .map_err(|error| anyhow!("failed to extract RF-DETR labels: {error}"))?;
    if dets_shape.len() != 3 || labels_shape.len() != 3 {
        bail!(
            "unexpected RF-DETR shapes {:?} / {:?}",
            dets_shape,
            labels_shape
        );
    }
    let queries = dets_shape[1] as usize;
    let classes = labels_shape[2] as usize;
    if queries == 0 || classes < 2 || boxes.len() < queries * 4 || logits.len() < queries * classes
    {
        bail!(
            "unexpected RF-DETR output sizes {:?} / {:?}",
            dets_shape,
            labels_shape
        );
    }

    for query in 0..queries {
        let base = query * classes;
        let mut best_score = 0.0f32;
        let mut best_category = 0usize;
        // Index 0 is background; category IDs 1..=90 follow.
        for category in 1..classes {
            let score = sigmoid(logits[base + category]);
            if score > best_score {
                best_score = score;
                best_category = category;
            }
        }
        if best_score < conf {
            continue;
        }
        let Some(class_id) = coco91_to_80(best_category as u32) else {
            continue;
        };

        let cx = boxes[query * 4];
        let cy = boxes[query * 4 + 1];
        let width = boxes[query * 4 + 2];
        let height = boxes[query * 4 + 3];
        if !(cx.is_finite() && cy.is_finite() && width.is_finite() && height.is_finite())
            || width <= 0.0
            || height <= 0.0
        {
            continue;
        }
        let x1 = ((cx - width * 0.5) * image_width).clamp(0.0, image_width - 1.0);
        let y1 = ((cy - height * 0.5) * image_height).clamp(0.0, image_height - 1.0);
        let x2 = ((cx + width * 0.5) * image_width).clamp(0.0, image_width - 1.0);
        let y2 = ((cy + height * 0.5) * image_height).clamp(0.0, image_height - 1.0);
        if x2 <= x1 || y2 <= y1 {
            continue;
        }

        candidates.push(Detection {
            x1,
            y1,
            x2,
            y2,
            score: best_score,
            class_id,
        });
    }
    Ok(())
}

fn sigmoid(value: f32) -> f32 {
    1.0 / (1.0 + (-value.clamp(-88.0, 88.0)).exp())
}

fn coco91_to_80(category_id: u32) -> Option<u32> {
    COCO80_CATEGORY_IDS
        .iter()
        .position(|&id| u32::from(id) == category_id)
        .map(|index| index as u32)
}

/// YOLOv8 exports differ: some emit normalized cxcywh, others already-pixel cxcywh.
/// Normalized coordinates are scaled by the network input size before the inverse
/// letterbox transform.
#[allow(clippy::too_many_arguments)]
fn restore_yolo_box(
    center_x: f32,
    center_y: f32,
    width: f32,
    height: f32,
    normalized: bool,
    input_size: f32,
    scale: f32,
    pad_x: f32,
    pad_y: f32,
    image_width: f32,
    image_height: f32,
) -> Option<[f32; 4]> {
    let factor = if normalized { input_size } else { 1.0 };
    restore_box(
        center_x * factor,
        center_y * factor,
        width * factor,
        height * factor,
        scale,
        pad_x,
        pad_y,
        image_width,
        image_height,
    )
}

/// Maps a YOLO `cx, cy, w, h` box from the letterboxed tensor back to the original image.
#[allow(clippy::too_many_arguments)]
fn restore_box(
    center_x: f32,
    center_y: f32,
    width: f32,
    height: f32,
    scale: f32,
    pad_x: f32,
    pad_y: f32,
    image_width: f32,
    image_height: f32,
) -> Option<[f32; 4]> {
    let x1 = ((center_x - width * 0.5 - pad_x) / scale).clamp(0.0, image_width - 1.0);
    let y1 = ((center_y - height * 0.5 - pad_y) / scale).clamp(0.0, image_height - 1.0);
    let x2 = ((center_x + width * 0.5 - pad_x) / scale).clamp(0.0, image_width - 1.0);
    let y2 = ((center_y + height * 0.5 - pad_y) / scale).clamp(0.0, image_height - 1.0);
    if x2 <= x1 || y2 <= y1 {
        None
    } else {
        Some([x1, y1, x2, y2])
    }
}

fn nms(
    candidates: &mut [Detection],
    keep: &mut Vec<bool>,
    iou_threshold: f32,
    boxes: &mut [BBox2D; MAX_DETECTIONS],
) -> usize {
    candidates.sort_unstable_by(|left, right| {
        right
            .score
            .partial_cmp(&left.score)
            .unwrap_or(core::cmp::Ordering::Equal)
    });
    keep.clear();
    keep.resize(candidates.len(), true);

    let mut count = 0usize;
    for index in 0..candidates.len() {
        if !keep[index] {
            continue;
        }
        if count == MAX_DETECTIONS {
            break;
        }
        let candidate = candidates[index];
        boxes[count] = BBox2D {
            x1: candidate.x1,
            y1: candidate.y1,
            x2: candidate.x2,
            y2: candidate.y2,
            score: candidate.score,
            class_id: candidate.class_id,
        };
        count += 1;

        for other in (index + 1)..candidates.len() {
            if !keep[other] || candidates[other].class_id != candidate.class_id {
                continue;
            }
            if iou(candidate, candidates[other]) > iou_threshold {
                keep[other] = false;
            }
        }
    }
    count
}

/// RF-DETR is a set predictor: keep the highest-scoring queries without NMS.
fn top_detections(candidates: &mut [Detection], boxes: &mut [BBox2D; MAX_DETECTIONS]) -> usize {
    candidates.sort_unstable_by(|left, right| {
        right
            .score
            .partial_cmp(&left.score)
            .unwrap_or(core::cmp::Ordering::Equal)
    });
    let count = candidates.len().min(MAX_DETECTIONS);
    for (index, candidate) in candidates.iter().take(count).enumerate() {
        boxes[index] = BBox2D {
            x1: candidate.x1,
            y1: candidate.y1,
            x2: candidate.x2,
            y2: candidate.y2,
            score: candidate.score,
            class_id: candidate.class_id,
        };
    }
    count
}

fn iou(left: Detection, right: Detection) -> f32 {
    let intersection_width = (left.x2.min(right.x2) - left.x1.max(right.x1)).max(0.0);
    let intersection_height = (left.y2.min(right.y2) - left.y1.max(right.y1)).max(0.0);
    let intersection = intersection_width * intersection_height;
    let left_area = (left.x2 - left.x1).max(0.0) * (left.y2 - left.y1).max(0.0);
    let right_area = (right.x2 - right.x1).max(0.0) * (right.y2 - right.y1).max(0.0);
    let union = left_area + right_area - intersection;
    if union <= 0.0 {
        0.0
    } else {
        intersection / union
    }
}

// ---------------------------------------------------------------------------
// Stats
// ---------------------------------------------------------------------------

struct Stats {
    window_start_ns: u64,
    window_frames: u64,
    window_pre_us: u64,
    window_infer_us: u64,
    window_post_us: u64,
    window_boxes: u64,
    global_infer_us: Vec<u64>,
}

impl Stats {
    fn new(now_ns: u64) -> Self {
        Self {
            window_start_ns: now_ns,
            window_frames: 0,
            window_pre_us: 0,
            window_infer_us: 0,
            window_post_us: 0,
            window_boxes: 0,
            global_infer_us: Vec::with_capacity(4096),
        }
    }

    fn record(&mut self, pre_us: u64, infer_us: u64, post_us: u64, boxes: u32) {
        self.window_frames += 1;
        self.window_pre_us += pre_us;
        self.window_infer_us += infer_us;
        self.window_post_us += post_us;
        self.window_boxes += boxes as u64;
        if self.global_infer_us.len() < 4096 {
            self.global_infer_us.push(infer_us);
        }
    }

    fn report_window(&mut self, now_ns: u64) {
        if self.window_frames == 0 || now_ns.saturating_sub(self.window_start_ns) < 1_000_000_000 {
            return;
        }
        let frames = self.window_frames as f64;
        println!(
            "[vision_detector] frames={} infer_ms={:.1} pre_ms={:.1} post_ms={:.1} boxes_avg={:.1}",
            self.window_frames,
            self.window_infer_us as f64 / frames / 1000.0,
            self.window_pre_us as f64 / frames / 1000.0,
            self.window_post_us as f64 / frames / 1000.0,
            self.window_boxes as f64 / frames
        );
        self.window_start_ns = now_ns;
        self.window_frames = 0;
        self.window_pre_us = 0;
        self.window_infer_us = 0;
        self.window_post_us = 0;
        self.window_boxes = 0;
    }

    fn print_global(&mut self) {
        if self.global_infer_us.is_empty() {
            println!("[global] no frames processed");
            return;
        }
        let frames = self.global_infer_us.len();
        let sum: u64 = self.global_infer_us.iter().sum();
        self.global_infer_us.sort_unstable();
        let p99 = self.global_infer_us[(frames * 99 / 100).min(frames - 1)];
        println!(
            "[global] frames={frames} infer_mean_ms={:.1} infer_p99_ms={:.1}",
            sum as f64 / frames as f64 / 1000.0,
            p99 as f64 / 1000.0
        );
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

    fn detection(x1: f32, y1: f32, x2: f32, y2: f32, score: f32, class_id: u32) -> Detection {
        Detection {
            x1,
            y1,
            x2,
            y2,
            score,
            class_id,
        }
    }

    #[test]
    fn iou_matches_hand_computed_value() {
        let left = detection(0.0, 0.0, 10.0, 10.0, 0.9, 0);
        let right = detection(5.0, 0.0, 15.0, 10.0, 0.8, 0);
        assert!((iou(left, right) - 50.0 / 150.0).abs() < 1.0e-6);
    }

    #[test]
    fn nms_suppresses_same_class_overlap_only() {
        let mut candidates = vec![
            detection(0.0, 0.0, 100.0, 100.0, 0.90, 0),
            detection(5.0, 5.0, 105.0, 105.0, 0.80, 0),
            detection(5.0, 5.0, 105.0, 105.0, 0.70, 1),
            detection(300.0, 300.0, 400.0, 400.0, 0.60, 0),
        ];
        let mut keep = vec![false; 4];
        let mut boxes = [BBox2D {
            x1: 0.0,
            y1: 0.0,
            x2: 0.0,
            y2: 0.0,
            score: 0.0,
            class_id: 0,
        }; MAX_DETECTIONS];
        let count = nms(&mut candidates, &mut keep, 0.45, &mut boxes);
        assert_eq!(count, 3);
    }

    #[test]
    fn normalized_yolo_coordinates_are_scaled_before_letterbox_inverse() {
        // A 640-input model emits normalized (0.5, 0.5, 0.1, 0.1); after letterbox
        // inversion on a 640x480 image this must be (288, 208)-(352, 272).
        let restored = restore_yolo_box(
            0.5, 0.5, 0.1, 0.1, true, 640.0, 1.0, 0.0, 80.0, 640.0, 480.0,
        )
        .expect("valid normalized box");
        assert!((restored[0] - 288.0).abs() < 1.0e-4);
        assert!((restored[1] - 208.0).abs() < 1.0e-4);
        assert!((restored[2] - 352.0).abs() < 1.0e-4);
        assert!((restored[3] - 272.0).abs() < 1.0e-4);

        // Pixel-space export: same numbers must be treated as pixels, not scaled again.
        let pixel = restore_yolo_box(
            320.0, 320.0, 64.0, 64.0, false, 640.0, 1.0, 0.0, 80.0, 640.0, 480.0,
        )
        .expect("valid pixel box");
        assert!((pixel[0] - 288.0).abs() < 1.0e-4);
        assert!((pixel[1] - 208.0).abs() < 1.0e-4);
        assert!((pixel[2] - 352.0).abs() < 1.0e-4);
        assert!((pixel[3] - 272.0).abs() < 1.0e-4);
    }

    #[test]
    fn letterbox_coordinates_restore_to_original_image() {
        let restored =
            restore_box(100.0, 200.0, 20.0, 40.0, 1.0, 0.0, 80.0, 640.0, 480.0).expect("valid box");
        assert!((restored[0] - 90.0).abs() < 1.0e-6);
        assert!((restored[1] - 100.0).abs() < 1.0e-6);
        assert!((restored[2] - 110.0).abs() < 1.0e-6);
        assert!((restored[3] - 140.0).abs() < 1.0e-6);
    }

    #[test]
    fn rfdetr_coco91_ids_map_to_contiguous_coco80() {
        assert_eq!(coco91_to_80(1), Some(0)); // person
        assert_eq!(coco91_to_80(2), Some(1)); // bicycle
        assert_eq!(coco91_to_80(3), Some(2)); // car
        assert_eq!(coco91_to_80(13), Some(11)); // stop sign
        assert_eq!(coco91_to_80(90), Some(79)); // toothbrush
        assert_eq!(coco91_to_80(12), None); // gap
        assert_eq!(coco91_to_80(0), None); // background
    }

    #[test]
    fn sigmoid_is_a_single_class_probability() {
        assert!((sigmoid(0.0) - 0.5).abs() < 1.0e-6);
        assert!(sigmoid(4.0) > 0.98);
        assert!(sigmoid(-4.0) < 0.02);
    }
}
