//! Schema-less MCAP recording and deterministic replay.
//!
//! Channels carry the Talos payload/user-header type details as MCAP channel
//! metadata, so replay can rebuild the exact iceoryx2 service type without any
//! message crate.

use std::collections::HashMap;
use std::io::BufWriter;
use std::path::Path;
use std::time::{Duration, Instant};

use anyhow::{anyhow, bail, Context, Result};
use mcap::records::MessageHeader as McapMessageHeader;
use mcap::{MessageStream, Writer};

use crate::observe::{self, RawPublisher, RawSubscriber, TypeDetailsRecord};
use crate::signals;

const META_ATTR_TYPE_NAME: &str = "talos.attr.type_name";
const META_ATTR_TYPE_HASH: &str = "talos.attr.type_hash";
const MESSAGE_ENCODING: &str = "talos.abi";
const POLL_INTERVAL: Duration = Duration::from_millis(1);

/// `talos record --topic t1,t2 --output file.mcap`.
pub fn record(topics: &[String], output: &Path, duration: Option<u64>) -> Result<()> {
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

    let file = std::fs::File::create(output)
        .with_context(|| format!("unable to create {}", output.display()))?;
    let mut writer = Writer::new(BufWriter::new(file))
        .map_err(|error| anyhow!("unable to initialise MCAP writer: {error}"))?;

    let mut channels = Vec::with_capacity(topics.len());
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

    signals::install()?;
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
        let now = Instant::now();
        if target > now {
            std::thread::sleep(target - now);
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
