//! Schema-less MCAP recording and deterministic replay.
//!
//! Channels carry the Talos payload/user-header type details as MCAP channel
//! metadata, so replay can rebuild the exact iceoryx2 service type without any
//! message crate.

use std::borrow::Cow;
use std::collections::{BTreeMap, HashMap};
use std::io::BufWriter;
use std::path::{Path, PathBuf};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use anyhow::{anyhow, bail, Context, Result};
use mcap::records::{MessageHeader as McapMessageHeader, Metadata as McapMetadata};
use mcap::{Attachment, Compression, MessageStream, WriteOptions, Writer};

use crate::observe::{self, RawPublisher, RawSubscriber, TypeDetailsRecord};
use crate::signals;

const META_ATTR_TYPE_NAME: &str = "talos.attr.type_name";
const META_ATTR_TYPE_HASH: &str = "talos.attr.type_hash";
const MESSAGE_ENCODING: &str = "talos.abi";
const RECORDING_METADATA_NAME: &str = "talos.recording";
const POLL_INTERVAL: Duration = Duration::from_millis(1);
const PLAY_INTERRUPT_INTERVAL: Duration = Duration::from_millis(20);

/// Chunk compression algorithm used by `talos record`.
#[non_exhaustive]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, clap::ValueEnum)]
pub enum RecordCompression {
    /// Store MCAP chunks uncompressed.
    #[default]
    None,
    /// Compress MCAP chunks with Zstandard.
    Zstd,
}

impl RecordCompression {
    fn as_str(self) -> &'static str {
        match self {
            Self::None => "none",
            Self::Zstd => "zstd",
        }
    }

    fn to_mcap(self) -> Option<Compression> {
        match self {
            Self::None => None,
            Self::Zstd => Some(Compression::Zstd),
        }
    }
}

/// Recording options for `talos record`.
#[derive(Debug, Clone, Default)]
pub struct RecordOptions {
    /// Chunk compression algorithm.
    pub compression: RecordCompression,
    /// Optional files (configs, calibrations) embedded as MCAP attachments.
    pub attachments: Vec<PathBuf>,
}

/// `talos record --topic t1,t2 --output file.mcap [--compress zstd] [--attach file]`.
pub fn record(topics: &[String], output: &Path, duration: Option<u64>) -> Result<()> {
    record_with_options(topics, output, duration, &RecordOptions::default())
}

/// `talos record` with explicit compression and attachment options.
pub fn record_with_options(
    topics: &[String],
    output: &Path,
    duration: Option<u64>,
    options: &RecordOptions,
) -> Result<()> {
    if topics.is_empty() {
        bail!("at least one --topic is required");
    }
    let node = observe::create_node("talos-record")?;
    let scanned = observe::scan_topics(&node)?;

    struct Channel {
        topic: String,
        channel_id: u16,
        subscriber: RawSubscriber,
        messages: u64,
    }

    let mut subscriptions = Vec::with_capacity(topics.len());
    for topic in topics {
        let info = scanned
            .iter()
            .find(|entry| &entry.name == topic)
            .ok_or_else(|| anyhow!("topic {topic:?} is not active (try `talos list`)"))?;
        // A recorder must not drop on a short scheduler stall: use the deepest queue the
        // publishers allow instead of the 1-deep sensor default.
        let buffer = info
            .subscriber_max_buffer_size
            .clamp(1, observe::PLAY_SUBSCRIBER_CAPACITY);
        let subscriber = RawSubscriber::open_with_buffer(&node, topic, &info.details, buffer)?;
        let mut metadata = info.details.to_metadata();
        if let Some(type_hash) = info.type_hash {
            metadata.insert(META_ATTR_TYPE_NAME.to_owned(), info.type_name.clone());
            metadata.insert(META_ATTR_TYPE_HASH.to_owned(), type_hash.to_string());
        }
        subscriptions.push((topic, subscriber, metadata));
    }

    let attachments = options
        .attachments
        .iter()
        .map(|path| {
            std::fs::read(path)
                .with_context(|| format!("unable to read attachment {}", path.display()))
                .map(|data| (path, data))
        })
        .collect::<Result<Vec<_>>>()?;
    signals::install()?;

    let file = std::fs::File::create(output)
        .with_context(|| format!("unable to create {}", output.display()))?;
    let write_opts = WriteOptions::new()
        .profile("talos")
        .library(concat!("talos-cli/", env!("CARGO_PKG_VERSION")))
        .compression(options.compression.to_mcap());
    let mut writer = Writer::with_options(BufWriter::new(file), write_opts)
        .map_err(|error| anyhow!("unable to initialise MCAP writer: {error}"))?;

    let mono_start = observe::monotonic_ns();
    let real_start = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_nanos() as u64)
        .unwrap_or(0);
    let wall_offset = (real_start as i128) - (mono_start as i128);
    let mut recording_meta = BTreeMap::new();
    recording_meta.insert(
        "talos_version".to_owned(),
        env!("CARGO_PKG_VERSION").to_owned(),
    );
    recording_meta.insert("abi_version".to_owned(), talos_abi::ABI_VERSION.to_string());
    recording_meta.insert("arch".to_owned(), std::env::consts::ARCH.to_owned());
    recording_meta.insert(
        "compression".to_owned(),
        options.compression.as_str().to_owned(),
    );
    recording_meta.insert("clock_monotonic_ns".to_owned(), mono_start.to_string());
    recording_meta.insert("clock_realtime_ns".to_owned(), real_start.to_string());
    recording_meta.insert("wall_offset_ns".to_owned(), wall_offset.to_string());
    recording_meta.insert("topics".to_owned(), topics.join(","));
    writer
        .write_metadata(&McapMetadata {
            name: RECORDING_METADATA_NAME.to_owned(),
            metadata: recording_meta,
        })
        .map_err(|error| anyhow!("unable to write MCAP metadata: {error}"))?;

    for (path, data) in attachments {
        let name = path
            .file_name()
            .map(|value| value.to_string_lossy().into_owned())
            .unwrap_or_else(|| path.display().to_string());
        writer
            .attach(&Attachment {
                log_time: mono_start,
                create_time: real_start,
                name,
                media_type: media_type_for(path).to_owned(),
                data: Cow::Owned(data),
            })
            .map_err(|error| {
                anyhow!(
                    "unable to write MCAP attachment {}: {error}",
                    path.display()
                )
            })?;
    }

    let mut channels = Vec::with_capacity(subscriptions.len());
    for (topic, subscriber, metadata) in subscriptions {
        let channel_id = writer
            .add_channel(0, topic, MESSAGE_ENCODING, &metadata)
            .map_err(|error| anyhow!("unable to add MCAP channel {topic:?}: {error}"))?;
        channels.push(Channel {
            topic: topic.clone(),
            channel_id,
            subscriber,
            messages: 0,
        });
    }

    let deadline = duration.map(|seconds| Instant::now() + Duration::from_secs(seconds));

    while !signals::interrupted() {
        if let Some(deadline) = deadline {
            if Instant::now() >= deadline {
                break;
            }
        }
        let mut progressed = false;
        for channel in &mut channels {
            while let Some(sample) = channel.subscriber.receive()? {
                let raw = observe::sample_bytes(&sample);
                let header = observe::read_header(raw);
                let (log_time, sequence) = match header {
                    Some(header) if header.timestamp_ns != 0 => {
                        (header.timestamp_ns, header.seq.min(u32::MAX as u64) as u32)
                    }
                    _ => (observe::monotonic_ns(), 0),
                };
                writer
                    .write_to_known_channel(
                        &McapMessageHeader {
                            channel_id: channel.channel_id,
                            sequence,
                            log_time,
                            publish_time: log_time,
                        },
                        raw,
                    )
                    .map_err(|error| anyhow!("MCAP write failed: {error}"))?;
                channel.messages += 1;
                progressed = true;
            }
        }
        if !progressed {
            std::thread::sleep(POLL_INTERVAL);
        }
    }

    writer
        .finish()
        .map_err(|error| anyhow!("unable to finalise MCAP file: {error}"))?;

    let total: u64 = channels.iter().map(|channel| channel.messages).sum();
    for channel in &channels {
        println!(
            "recorded {} messages on {}",
            channel.messages, channel.topic
        );
    }
    println!("recorded {total} messages -> {}", output.display());
    Ok(())
}

/// Read-only memory mapping for streaming large MCAP files without loading them into RAM.
struct MmapFile {
    ptr: *mut libc::c_void,
    len: usize,
}

impl MmapFile {
    fn open(path: &Path) -> Result<Self> {
        use std::os::unix::io::AsRawFd;

        let file = std::fs::File::open(path)
            .with_context(|| format!("unable to open {}", path.display()))?;
        let len = usize::try_from(
            file.metadata()
                .with_context(|| format!("unable to stat {}", path.display()))?
                .len(),
        )
        .context("MCAP file too large to map")?;
        if len == 0 {
            return Ok(Self {
                ptr: core::ptr::null_mut(),
                len: 0,
            });
        }
        // SAFETY: `file.as_raw_fd()` is a valid open file descriptor of length `len > 0`;
        // `MAP_PRIVATE | PROT_READ` creates an immutable read-only mapping owned by `MmapFile`.
        let ptr = unsafe {
            libc::mmap(
                core::ptr::null_mut(),
                len,
                libc::PROT_READ,
                libc::MAP_PRIVATE,
                file.as_raw_fd(),
                0,
            )
        };
        if ptr == libc::MAP_FAILED {
            return Err(std::io::Error::last_os_error())
                .with_context(|| format!("unable to mmap {}", path.display()));
        }
        Ok(Self { ptr, len })
    }

    fn as_slice(&self) -> &[u8] {
        if self.len == 0 {
            return &[];
        }
        // SAFETY: `self.ptr` is a valid read-only mapping of `self.len` bytes for `&self`.
        unsafe { core::slice::from_raw_parts(self.ptr.cast::<u8>(), self.len) }
    }
}

impl Drop for MmapFile {
    fn drop(&mut self) {
        if self.len > 0 && !self.ptr.is_null() {
            // SAFETY: `self.ptr` and `self.len` come from a successful `libc::mmap` call.
            unsafe {
                libc::munmap(self.ptr, self.len);
            }
        }
    }
}

/// `talos play <file.mcap> [--rate N]`.
pub fn play(file: &Path, rate: f64) -> Result<()> {
    if !(rate.is_finite() && rate > 0.0) {
        bail!("--rate must be a positive number");
    }
    let mapping = MmapFile::open(file)?;
    let bytes = mapping.as_slice();
    let node = observe::create_node("talos-play")?;
    signals::install()?;

    let mut publishers: HashMap<u16, RawPublisher> = HashMap::new();
    let mut origin: Option<u64> = None;
    let mut start: Option<Instant> = None;
    let mut replayed: u64 = 0;

    for message in MessageStream::new(bytes)
        .map_err(|error| anyhow!("unable to parse MCAP {}: {error}", file.display()))?
    {
        if signals::interrupted() {
            break;
        }
        let message = message.map_err(|error| anyhow!("MCAP read failed: {error}"))?;
        let channel = &message.channel;

        if let std::collections::hash_map::Entry::Vacant(entry) = publishers.entry(channel.id) {
            let details = TypeDetailsRecord::from_metadata(&channel.metadata)
                .with_context(|| format!("channel {} lacks Talos type metadata", channel.topic))?;
            let attr_name = channel
                .metadata
                .get(META_ATTR_TYPE_NAME)
                .map(String::as_str);
            let attr_hash = channel
                .metadata
                .get(META_ATTR_TYPE_HASH)
                .and_then(|text| text.parse::<u64>().ok());
            let publisher = RawPublisher::open_or_create(
                &node,
                &channel.topic,
                &details,
                attr_name,
                attr_hash,
            )?;
            entry.insert(publisher);
            println!(
                "playing {} ({}B payload)",
                channel.topic,
                details.payload_size()
            );
        }

        let first = *origin.get_or_insert(message.log_time);
        let begin = *start.get_or_insert_with(Instant::now);
        let offset_ns = message.log_time.saturating_sub(first);
        let scaled = (offset_ns as f64 / rate) as u64;
        let target = begin + Duration::from_nanos(scaled);
        while !signals::interrupted() {
            let remaining = target.saturating_duration_since(Instant::now());
            if remaining.is_zero() {
                break;
            }
            std::thread::sleep(remaining.min(PLAY_INTERRUPT_INTERVAL));
        }
        if signals::interrupted() {
            break;
        }

        publishers
            .get(&channel.id)
            .expect("inserted above")
            .send_raw(&message.data)?;
        replayed += 1;
    }

    println!("replayed {replayed} messages from {}", file.display());
    Ok(())
}

fn media_type_for(path: &Path) -> &'static str {
    match path.extension().and_then(|ext| ext.to_str()) {
        Some("toml") => "application/toml",
        Some("json") => "application/json",
        Some("yaml" | "yml") => "application/yaml",
        Some("txt" | "md") => "text/plain",
        _ => "application/octet-stream",
    }
}
