//! Minimal pure-Rust ROS 1 bag reader.
//!
//! The ROS 1 batch format is simple enough that pulling in `rosbag` (which links the
//! C bzip2/lz4 libraries) would violate Talos' pure-Rust constraint. This reader handles
//! the uncompressed `.bag` files used by the Livox dataset and reports a clear error for
//! compressed chunks.
//!
//! The format reference is the `rosbag` crate's source (`record.rs`, `field_iter.rs`,
//! `record_types/*`), which was inspected before writing this implementation. In
//! particular, connection records in this bag store metadata as length-prefixed
//! `key=value` strings, and the chunk `size` field is not trustworthy for these files
//! (it is `1` even for ~1 MiB chunks), so the actual record data length is used.

use std::collections::HashMap;
use std::fs::File;
use std::io::{Read, Seek, SeekFrom};
use std::path::Path;

use anyhow::{bail, Context, Result};

const MAGIC: &[u8] = b"#ROSBAG V2.0\n";
const OP_BAG_HEADER: u8 = 0x03;
const OP_MESSAGE_DATA: u8 = 0x02;
const OP_CHUNK: u8 = 0x05;
const OP_CONNECTION: u8 = 0x07;
const OP_INDEX_DATA: u8 = 0x04;
const OP_CHUNK_INFO: u8 = 0x06;
const MAX_HEADER_BYTES: usize = 1 << 20;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Compression {
    None,
    Bz2,
    Lz4,
}

#[derive(Debug, Default)]
struct HeaderFields {
    op: u8,
    conn: Option<u32>,
    time_ns: Option<u64>,
    compression: Option<Compression>,
    chunk_count: Option<u32>,
}

/// Metadata from a ROS bag connection record.
#[derive(Debug, Clone)]
pub struct ConnectionInfo {
    pub topic: String,
    pub message_type: String,
}

/// Whether the replay should keep going after a message.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Control {
    Continue,
    Stop,
}

/// Re-openable ROS 1 bag reader.
pub struct BagReader {
    file: File,
}

impl BagReader {
    pub fn open(path: &Path) -> Result<Self> {
        let file =
            File::open(path).with_context(|| format!("failed to open bag `{}`", path.display()))?;
        Ok(Self { file })
    }

    /// Iterate every message in bag record-time order.
    ///
    /// `on_message` receives the connection metadata, the bag record timestamp in
    /// nanoseconds since the Unix epoch, and the serialized ROS message payload.
    pub fn replay<F>(&mut self, mut on_message: F) -> Result<()>
    where
        F: FnMut(&ConnectionInfo, u64, &[u8]) -> Result<Control>,
    {
        self.file.seek(SeekFrom::Start(0))?;
        let mut magic = [0u8; MAGIC.len()];
        self.file.read_exact(&mut magic)?;
        if magic != *MAGIC {
            bail!("not a ROS 1 bag (bad magic)");
        }

        let mut header_buf = Vec::new();
        let mut data_buf = Vec::new();

        let bag_header = read_record_header(&mut self.file, &mut header_buf)?;
        if bag_header.op != OP_BAG_HEADER {
            bail!("bag does not start with a bag-header record");
        }
        let chunk_count = bag_header
            .chunk_count
            .context("bag header has no chunk_count field")?;
        // The bag-header record's data is a fixed-size padding area, not fields.
        skip_record_data(&mut self.file)?;

        let mut connections: HashMap<u32, ConnectionInfo> = HashMap::new();
        let mut chunk = Vec::new();
        let mut chunks_seen = 0u32;

        while chunks_seen < chunk_count {
            let header = read_record_header(&mut self.file, &mut header_buf)?;
            match header.op {
                OP_CONNECTION => {
                    let id = header
                        .conn
                        .context("connection record is missing its connection id")?;
                    read_record_data(&mut self.file, &mut data_buf)?;
                    connections.insert(id, parse_connection(&data_buf)?);
                }
                OP_CHUNK => {
                    read_record_data(&mut self.file, &mut chunk)?;
                    match header.compression {
                        Some(Compression::None) | None => {}
                        Some(other) => bail!(
                            "chunk uses {other:?} compression; this reader only supports \
                             uncompressed bags"
                        ),
                    }

                    let mut pos = 0usize;
                    while pos < chunk.len() {
                        let (inner_header, message_data) = parse_nested_record(&chunk, &mut pos)?;
                        match inner_header.op {
                            OP_CONNECTION => {
                                let id = inner_header.conn.context(
                                    "connection record inside chunk is missing its connection id",
                                )?;
                                connections.insert(id, parse_connection(message_data)?);
                            }
                            OP_MESSAGE_DATA => {
                                let id = inner_header
                                    .conn
                                    .context("message record is missing its connection id")?;
                                let time_ns = inner_header
                                    .time_ns
                                    .context("message record is missing its timestamp")?;
                                if let Some(info) = connections.get(&id) {
                                    if on_message(info, time_ns, message_data)? == Control::Stop {
                                        return Ok(());
                                    }
                                }
                            }
                            _ => {}
                        }
                    }
                    chunks_seen += 1;
                }
                OP_INDEX_DATA | OP_CHUNK_INFO => {
                    skip_record_data(&mut self.file)?;
                }
                other => {
                    bail!("unexpected top-level ROS bag record op 0x{other:02x}");
                }
            }
        }

        Ok(())
    }
}

fn read_record_header(file: &mut File, buf: &mut Vec<u8>) -> Result<HeaderFields> {
    let len = read_u32_file(file)? as usize;
    if len > MAX_HEADER_BYTES {
        bail!("ROS bag record header is too large ({len} bytes)");
    }
    buf.resize(len, 0);
    file.read_exact(buf)?;
    parse_header_fields(buf)
}

fn read_record_data(file: &mut File, buf: &mut Vec<u8>) -> Result<()> {
    let len = read_u32_file(file)? as usize;
    buf.resize(len, 0);
    file.read_exact(buf)?;
    Ok(())
}

fn skip_record_data(file: &mut File) -> Result<()> {
    let len = read_u32_file(file)? as u64;
    file.seek(SeekFrom::Current(len as i64))?;
    Ok(())
}

fn read_u32_file(file: &mut File) -> Result<u32> {
    let mut bytes = [0u8; 4];
    file.read_exact(&mut bytes)?;
    Ok(u32::from_le_bytes(bytes))
}

fn read_u32_at(buf: &[u8], pos: &mut usize) -> Result<u32> {
    let bytes = buf
        .get(*pos..*pos + 4)
        .context("unexpected end of ROS bag record")?;
    *pos += 4;
    Ok(u32::from_le_bytes(bytes.try_into().expect("4 bytes")))
}

fn parse_header_fields(buf: &[u8]) -> Result<HeaderFields> {
    let mut fields = HeaderFields::default();
    let mut pos = 0usize;

    while pos < buf.len() {
        let len = read_u32_at(buf, &mut pos)? as usize;
        let end = pos
            .checked_add(len)
            .context("ROS bag field length overflow")?;
        let field = buf
            .get(pos..end)
            .context("truncated ROS bag header field")?;
        pos = end;

        let eq = field
            .iter()
            .position(|&byte| byte == b'=')
            .context("ROS bag header field has no '='")?;
        let name = &field[..eq];
        let value = &field[eq + 1..];

        match name {
            b"op" => {
                fields.op = *value.first().context("empty ROS bag op field")?;
            }
            b"conn" => {
                if value.len() != 4 {
                    bail!("malformed ROS bag conn field");
                }
                fields.conn = Some(u32::from_le_bytes(value.try_into().expect("4 bytes")));
            }
            b"time" => {
                if value.len() < 8 {
                    bail!("malformed ROS bag time field");
                }
                let sec = u32::from_le_bytes(value[..4].try_into().expect("4 bytes"));
                let nsec = u32::from_le_bytes(value[4..8].try_into().expect("4 bytes"));
                fields.time_ns = Some(u64::from(sec) * 1_000_000_000 + u64::from(nsec));
            }
            b"compression" => {
                fields.compression = Some(match value {
                    b"none" => Compression::None,
                    b"bz2" => Compression::Bz2,
                    b"lz4" => Compression::Lz4,
                    other => bail!(
                        "unknown ROS bag compression `{}`",
                        String::from_utf8_lossy(other)
                    ),
                });
            }
            b"chunk_count" => {
                if value.len() != 4 {
                    bail!("malformed chunk_count field");
                }
                fields.chunk_count = Some(u32::from_le_bytes(value.try_into().expect("4 bytes")));
            }
            _ => {}
        }
    }

    Ok(fields)
}

fn parse_connection(data: &[u8]) -> Result<ConnectionInfo> {
    let mut topic = None;
    let mut message_type = None;
    let mut pos = 0usize;

    while pos < data.len() {
        let len = read_u32_at(data, &mut pos)? as usize;
        let end = pos
            .checked_add(len)
            .context("connection field length overflow")?;
        let field = data.get(pos..end).context("truncated connection field")?;
        pos = end;
        let eq = field
            .iter()
            .position(|&byte| byte == b'=')
            .context("connection field has no '='")?;
        let name = &field[..eq];
        let value = &field[eq + 1..];
        match name {
            b"topic" => topic = Some(String::from_utf8_lossy(value).into_owned()),
            b"type" => message_type = Some(String::from_utf8_lossy(value).into_owned()),
            _ => {}
        }
    }

    Ok(ConnectionInfo {
        topic: topic.context("connection record has no topic")?,
        message_type: message_type.context("connection record has no message type")?,
    })
}

fn parse_nested_record<'a>(buf: &'a [u8], pos: &mut usize) -> Result<(HeaderFields, &'a [u8])> {
    let header_len = read_u32_at(buf, pos)? as usize;
    let header_end = (*pos)
        .checked_add(header_len)
        .context("nested record header overflow")?;
    let header = parse_header_fields(
        buf.get(*pos..header_end)
            .context("truncated nested record header")?,
    )?;
    *pos = header_end;

    let data_len = read_u32_at(buf, pos)? as usize;
    let data_end = (*pos)
        .checked_add(data_len)
        .context("nested record data overflow")?;
    let data = buf
        .get(*pos..data_end)
        .context("truncated nested record data")?;
    *pos = data_end;

    Ok((header, data))
}
