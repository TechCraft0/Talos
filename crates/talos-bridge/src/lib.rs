//! Talos L4 bypass bridge.
//!
//! This is the only Talos crate allowed to depend on `tokio`, network stacks and image
//! codecs. It runs as a separate process, attaches to whitelisted topics as a slow
//! `Qos::Sensor` consumer and pushes decimated frames to Foxglove Studio over WebSocket.
//! Because sensor topics keep only the latest sample, a stalled PC client can never apply
//! backpressure to the publishers.

#![deny(unsafe_op_in_unsafe_fn)]
#![deny(clippy::undocumented_unsafe_blocks)]

pub mod encoder;
pub mod foxglove;

use core::mem::size_of;
use std::collections::HashMap;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use anyhow::{bail, Context as _, Result};
use futures_util::{SinkExt, StreamExt};
use serde_json::{json, Value};
use talos_abi::{DynamicMsg, MsgHeader, TypeHash, MSG_MAGIC};
use talos_core::context::Context;
use talos_core::raw::{discover_type_name, ByteSubscriber};
use talos_core::transport::Qos;
use talos_msgs::{CompressedImage, Detection2D, Detection2DArray, Image, Odometry, PointCloud};
use tokio::net::{TcpListener, TcpStream};
use tokio::sync::broadcast;

use crate::encoder::{CpuJpegEncoder, FrameEncoder, ImageFrame};

/// Stable hash of [`talos_msgs::CompressedImage`].
pub const COMPRESSED_IMAGE_HASH: u64 = CompressedImage::TYPE_HASH;

/// Command-line usage.
pub const USAGE: &str = "talos-bridge --topics /cam_front/image,/det_out [--fps 5] \
[--bind 127.0.0.1:8765] [--max-width 1280] [--quality 75]";

/// Bridge configuration.
#[derive(Clone, Debug)]
pub struct Config {
    /// Whitelisted topics; empty means "nothing to stream".
    pub topics: Vec<String>,
    /// Target frames per second per topic.
    pub fps: f64,
    /// WebSocket bind address.
    pub bind: String,
    /// Maximum encoded image width (CPU downscale threshold).
    pub max_width: u32,
    /// JPEG quality.
    pub jpeg_quality: u8,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            topics: Vec::new(),
            fps: 5.0,
            bind: "127.0.0.1:8765".to_owned(),
            max_width: 1280,
            jpeg_quality: 75,
        }
    }
}

impl Config {
    /// Parses `--topics`, `--fps`, `--bind`, `--max-width` and `--quality`.
    pub fn parse<I: Iterator<Item = String>>(mut arguments: I) -> Result<Self> {
        let mut config = Self::default();
        let mut topics = None;
        while let Some(argument) = arguments.next() {
            match argument.as_str() {
                "--topics" => topics = Some(arguments.next().context("--topics needs a value")?),
                "--fps" => {
                    config.fps = arguments
                        .next()
                        .context("--fps needs a value")?
                        .parse()
                        .context("invalid --fps")?
                }
                "--bind" => config.bind = arguments.next().context("--bind needs a value")?,
                "--max-width" => {
                    config.max_width = arguments
                        .next()
                        .context("--max-width needs a value")?
                        .parse()
                        .context("invalid --max-width")?
                }
                "--quality" => {
                    config.jpeg_quality = arguments
                        .next()
                        .context("--quality needs a value")?
                        .parse()
                        .context("invalid --quality")?
                }
                other => bail!("unknown argument {other:?}\n{USAGE}"),
            }
        }
        let topics = topics.context(USAGE)?;
        config.topics = topics
            .split(',')
            .map(str::trim)
            .filter(|topic| !topic.is_empty())
            .map(str::to_owned)
            .collect();
        if config.topics.is_empty() {
            bail!("at least one topic is required\n{USAGE}");
        }
        if !(config.fps.is_finite() && config.fps > 0.0) {
            bail!("--fps must be positive");
        }
        Ok(config)
    }
}

/// One advertised Foxglove channel.
#[derive(Clone, Debug)]
pub struct Channel {
    /// Foxglove channel id (1-based).
    pub id: u32,
    /// Talos topic name.
    pub topic: String,
    /// Foxglove schema name.
    pub schema: &'static str,
}

/// One encoded frame ready for broadcast.
#[derive(Clone, Debug)]
pub struct Frame {
    /// Target Foxglove channel.
    pub channel_id: u32,
    /// Sample monotonic timestamp in nanoseconds (from `MsgHeader::timestamp_ns`).
    pub timestamp_ns: u64,
    /// JSON payload.
    pub payload: Vec<u8>,
}

/// Shared bridge state: advertised channels plus the bounded broadcast ring.
pub struct Shared {
    /// Advertised channels.
    pub channels: Vec<Channel>,
    sender: broadcast::Sender<Frame>,
}

impl Shared {
    /// Creates a subscriber for the frame broadcast; slow clients lag and drop frames.
    pub fn subscribe(&self) -> broadcast::Receiver<Frame> {
        self.sender.subscribe()
    }
}

/// Running bridge worker.
pub struct Bridge {
    shared: Arc<Shared>,
    stop: Arc<AtomicBool>,
    thread: Option<JoinHandle<()>>,
}

impl Bridge {
    /// Builds the channel table, starts the polling thread and returns the bridge.
    pub fn start(config: Config) -> Result<Self> {
        let channels: Vec<Channel> = config
            .topics
            .iter()
            .enumerate()
            .map(|(index, topic)| Channel {
                id: index as u32 + 1,
                topic: topic.clone(),
                schema: schema_for(discover_type_name(topic).ok().flatten().as_deref()),
            })
            .collect();
        let (sender, _) = broadcast::channel(16);
        let shared = Arc::new(Shared { channels, sender });
        let stop = Arc::new(AtomicBool::new(false));
        let worker_shared = shared.clone();
        let worker_stop = stop.clone();
        let thread = thread::Builder::new()
            .name("talos-bridge-poll".to_owned())
            .spawn(move || run_poll(config, worker_shared, worker_stop))
            .context("spawn bridge poll thread")?;
        Ok(Self {
            shared,
            stop,
            thread: Some(thread),
        })
    }

    /// Shared state used by the WebSocket server.
    pub fn shared(&self) -> Arc<Shared> {
        self.shared.clone()
    }
}

impl Drop for Bridge {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        if let Some(thread) = self.thread.take() {
            let _ = thread.join();
        }
    }
}

fn schema_for(type_name: Option<&str>) -> &'static str {
    match type_name {
        Some(name) if name.ends_with("CompressedImage") => "foxglove.CompressedImage",
        Some(name) if name.ends_with("Detection2DArray") => "foxglove.ImageAnnotations",
        Some(name) if name.ends_with("PointCloud") => "foxglove.PointCloud",
        Some(name) if name.ends_with("Image") => "foxglove.CompressedImage",
        Some(name) if name.ends_with("Odometry") => "foxglove.PoseInFrame",
        _ => "talos.Raw",
    }
}

fn run_poll(config: Config, shared: Arc<Shared>, stop: Arc<AtomicBool>) {
    let context = match Context::create("talos-bridge") {
        Ok(context) => context,
        Err(error) => {
            eprintln!("talos-bridge: unable to create node: {error}");
            return;
        }
    };
    let encoder = CpuJpegEncoder::new(config.max_width, config.jpeg_quality);
    let period = Duration::from_secs_f64(1.0 / config.fps);
    let count = config.topics.len();
    let mut subscribers: Vec<Option<ByteSubscriber>> = (0..count).map(|_| None).collect();
    let mut next_frame = vec![Instant::now(); count];
    let mut last_attempt = vec![Instant::now() - Duration::from_secs(1); count];

    while !stop.load(Ordering::Relaxed) {
        for index in 0..count {
            if subscribers[index].is_none() {
                if last_attempt[index].elapsed() < Duration::from_millis(100) {
                    continue;
                }
                last_attempt[index] = Instant::now();
                if let Ok(subscriber) =
                    ByteSubscriber::open(context.node(), &config.topics[index], Qos::Sensor)
                {
                    subscribers[index] = Some(subscriber);
                }
                continue;
            }
            let subscriber = subscribers[index].as_ref().expect("checked above");
            match subscriber.receive() {
                Ok(Some(sample)) => {
                    let now = Instant::now();
                    if now < next_frame[index] {
                        continue;
                    }
                    next_frame[index] = now + period;
                    if let Some((timestamp_ns, payload)) =
                        encode_sample_with_timestamp(sample.bytes(), &encoder)
                    {
                        let _ = shared.sender.send(Frame {
                            channel_id: shared.channels[index].id,
                            timestamp_ns,
                            payload,
                        });
                    }
                }
                Ok(None) => {}
                Err(_) => subscribers[index] = None,
            }
        }
        thread::sleep(Duration::from_millis(1));
    }
}

/// Converts one raw Talos sample into a Foxglove JSON payload.
pub fn encode_sample(bytes: &[u8], encoder: &dyn FrameEncoder) -> Option<Vec<u8>> {
    encode_sample_with_timestamp(bytes, encoder).map(|(_, payload)| payload)
}

fn encode_sample_with_timestamp(
    bytes: &[u8],
    encoder: &dyn FrameEncoder,
) -> Option<(u64, Vec<u8>)> {
    if bytes.len() < size_of::<MsgHeader>() {
        return None;
    }
    // SAFETY: length checked; `read_unaligned` accepts any alignment.
    let header: MsgHeader = unsafe { core::ptr::read_unaligned(bytes.as_ptr().cast()) };
    if header.magic != MSG_MAGIC {
        return None;
    }
    let value = match header.type_hash {
        Image::TYPE_HASH => {
            if bytes.len() < talos_abi::DYNAMIC_PAYLOAD_OFFSET {
                return None;
            }
            let meta: [u8; talos_abi::META_HEADER_SIZE] = bytes
                [talos_abi::MSG_HEADER_SIZE..talos_abi::DYNAMIC_PAYLOAD_OFFSET]
                .try_into()
                .ok()?;
            let metadata = Image::from_meta_bytes(&meta);
            let frame = ImageFrame {
                width: metadata.width,
                height: metadata.height,
                stride: metadata.stride,
                format: metadata.pixel_format,
                data: &bytes[talos_abi::DYNAMIC_PAYLOAD_OFFSET..],
            };
            let jpeg = encoder.encode(&frame).ok()??;
            foxglove::compressed_image(&header, &jpeg)
        }
        PointCloud::TYPE_HASH => {
            if bytes.len() < talos_abi::DYNAMIC_PAYLOAD_OFFSET {
                return None;
            }
            let meta: [u8; talos_abi::META_HEADER_SIZE] = bytes
                [talos_abi::MSG_HEADER_SIZE..talos_abi::DYNAMIC_PAYLOAD_OFFSET]
                .try_into()
                .ok()?;
            let metadata = PointCloud::from_meta_bytes(&meta);
            foxglove::point_cloud(
                &header,
                metadata.point_stride,
                metadata.point_format,
                &bytes[talos_abi::DYNAMIC_PAYLOAD_OFFSET..],
                metadata.point_count,
            )?
        }
        COMPRESSED_IMAGE_HASH => {
            let payload = bytes
                .get(talos_abi::DYNAMIC_PAYLOAD_OFFSET..)
                .unwrap_or_default();
            foxglove::compressed_image_raw(&header, payload, guess_format(payload))
        }
        Odometry::TYPE_HASH => {
            if bytes.len() < size_of::<Odometry>() {
                return None;
            }
            // SAFETY: length checked and the source is a complete fixed-size message.
            let odometry: Odometry = unsafe { core::ptr::read_unaligned(bytes.as_ptr().cast()) };
            foxglove::pose_in_frame(&header, &odometry)
        }
        Detection2DArray::TYPE_HASH => {
            if bytes.len() < size_of::<Detection2DArray>() {
                return None;
            }
            // SAFETY: length checked and the source is a complete fixed-size message.
            let array: Detection2DArray =
                unsafe { core::ptr::read_unaligned(bytes.as_ptr().cast()) };
            let count = (array.count as usize).min(array.detections.len());
            let detections: &[Detection2D] = &array.detections[..count];
            foxglove::image_annotations(&header, detections)
        }
        _ => {
            warn_unknown_type(header.type_hash);
            return None;
        }
    };
    let payload = serde_json::to_vec(&value).ok()?;
    Some((header.timestamp_ns, payload))
}

/// Emits at most one warning per unknown `type_hash` every five seconds.
fn warn_unknown_type(type_hash: u64) {
    use std::sync::atomic::{AtomicU64, Ordering};
    use std::time::Instant;

    const WINDOW_NS: u64 = 5_000_000_000;
    static START: std::sync::OnceLock<Instant> = std::sync::OnceLock::new();
    static LAST_HASH: AtomicU64 = AtomicU64::new(0);
    static LAST_AT_NS: AtomicU64 = AtomicU64::new(0);

    let now_ns = START.get_or_init(Instant::now).elapsed().as_nanos() as u64;
    let last_at = LAST_AT_NS.load(Ordering::Relaxed);
    if LAST_HASH.load(Ordering::Relaxed) == type_hash && now_ns.saturating_sub(last_at) < WINDOW_NS
    {
        return;
    }
    LAST_HASH.store(type_hash, Ordering::Relaxed);
    LAST_AT_NS.store(now_ns, Ordering::Relaxed);
    eprintln!(
        "talos-bridge: dropping sample with unknown type_hash {type_hash:#018x} \
         (warnings are rate-limited)"
    );
}

fn guess_format(payload: &[u8]) -> &'static str {
    if payload.starts_with(&[0xFF, 0xD8]) {
        "jpeg"
    } else if payload.starts_with(&[0x89, b'P', b'N', b'G']) {
        "png"
    } else {
        "jpeg"
    }
}

fn server_info() -> String {
    json!({
        "op": "serverInfo",
        "name": "talos-bridge",
        "capabilities": [],
        "supportedEncodings": ["json"],
        "metadata": {
            "talos_version": env!("CARGO_PKG_VERSION"),
        },
    })
    .to_string()
}

fn advertise(shared: &Shared) -> String {
    let channels: Vec<Value> = shared
        .channels
        .iter()
        .map(|channel| {
            json!({
                "id": channel.id,
                "topic": channel.topic,
                "encoding": "json",
                "schemaName": channel.schema,
                "schema": "",
            })
        })
        .collect();
    json!({"op": "advertise", "channels": channels}).to_string()
}

fn apply_client_message(text: &str, shared: &Shared, subscriptions: &mut HashMap<u32, u32>) {
    let Ok(message) = serde_json::from_str::<Value>(text) else {
        return;
    };
    match message.get("op").and_then(Value::as_str) {
        Some("subscribe") => {
            let Some(items) = message.get("subscriptions").and_then(Value::as_array) else {
                return;
            };
            for item in items {
                let Some(sub_id) = item.get("id").and_then(Value::as_u64) else {
                    continue;
                };
                let Some(chan_id) = item.get("channelId").and_then(Value::as_u64) else {
                    continue;
                };
                let (Ok(sub_id), Ok(chan_id)) = (u32::try_from(sub_id), u32::try_from(chan_id))
                else {
                    continue;
                };
                if shared.channels.iter().any(|ch| ch.id == chan_id) {
                    subscriptions.insert(sub_id, chan_id);
                }
            }
        }
        Some("unsubscribe") => {
            let Some(ids) = message.get("subscriptionIds").and_then(Value::as_array) else {
                return;
            };
            for id in ids {
                if let Some(sub_id) = id.as_u64().and_then(|v| u32::try_from(v).ok()) {
                    subscriptions.remove(&sub_id);
                }
            }
        }
        _ => {}
    }
}

/// Serves Foxglove WebSocket clients forever.
pub async fn serve(listener: TcpListener, shared: Arc<Shared>) -> Result<()> {
    loop {
        let (stream, peer) = listener.accept().await.context("accept websocket")?;
        let shared = shared.clone();
        tokio::spawn(async move {
            if let Err(error) = handle_client(stream, shared).await {
                eprintln!("talos-bridge: client {peer} disconnected: {error}");
            }
        });
    }
}

async fn handle_client(stream: TcpStream, shared: Arc<Shared>) -> Result<()> {
    use tokio_tungstenite::tungstenite::handshake::server::{Request, Response};
    use tokio_tungstenite::tungstenite::http::HeaderValue;
    use tokio_tungstenite::tungstenite::Message;

    let mut socket =
        tokio_tungstenite::accept_hdr_async(stream, |request: &Request, mut response: Response| {
            if let Some(protocols) = request.headers().get("sec-websocket-protocol") {
                if protocols
                    .to_str()
                    .unwrap_or_default()
                    .split(',')
                    .any(|proto| proto.trim() == foxglove::SUBPROTOCOL)
                {
                    response.headers_mut().insert(
                        "sec-websocket-protocol",
                        HeaderValue::from_static(foxglove::SUBPROTOCOL),
                    );
                }
            }
            Ok(response)
        })
        .await
        .context("websocket handshake")?;

    socket
        .send(Message::Text(server_info()))
        .await
        .context("send serverInfo")?;
    socket
        .send(Message::Text(advertise(&shared)))
        .await
        .context("send advertise")?;

    let mut subscriptions: HashMap<u32, u32> = HashMap::new();
    let mut receiver = shared.subscribe();
    loop {
        tokio::select! {
            incoming = socket.next() => {
                match incoming {
                    Some(Ok(Message::Text(text))) => {
                        apply_client_message(&text, &shared, &mut subscriptions);
                    }
                    Some(Ok(Message::Close(_))) | None => break,
                    Some(Err(error)) => return Err(error.into()),
                    Some(Ok(_)) => {}
                }
            }
            frame = receiver.recv() => {
                match frame {
                    Ok(frame) => {
                        for (&sub_id, &chan_id) in &subscriptions {
                            if chan_id == frame.channel_id {
                                let message = foxglove::message_frame(
                                    sub_id,
                                    frame.timestamp_ns,
                                    &frame.payload,
                                );
                                socket
                                    .send(Message::Binary(message))
                                    .await
                                    .context("send frame")?;
                            }
                        }
                    }
                    Err(broadcast::error::RecvError::Lagged(_)) => continue,
                    Err(broadcast::error::RecvError::Closed) => break,
                }
            }
        }
    }
    Ok(())
}
