//! Talos L0 ABI contract.
//!
//! This crate is deliberately dependency-free and `no_std` compatible: it defines only
//! `#[repr(C)]` primitives shared by the runtime, diagnostics, FFI and external nodes.
//! In particular it must not depend on `iceoryx2` or any other runtime.
//!
//! # Wire layout for dynamic messages
//!
//! ```text
//! 0..64      MsgHeader   (64 bytes, 64-byte aligned)
//! 64..128    MetaHeader  (64-byte, message-specific metadata block)
//! 128..128+N Payload     (N bytes, starts 64-byte aligned)
//! ```
//!
//! The `MetaHeader` region is not a generic struct: each dynamic message crate defines
//! its own `#[repr(C, align(64))]` 64-byte view (for example `talos_msgs::Image`). The
//! concrete type is identified by [`MsgHeader::type_hash`], so the runtime and C/C++
//! consumers interpret the same bytes without an extra tag or a second layout.
//!
//! Fixed-size messages use a `#[repr(C, align(64))]` struct containing a [`MsgHeader`]
//! followed by the concrete payload fields.

#![cfg_attr(not(test), no_std)]
#![deny(missing_docs)]
#![deny(unsafe_op_in_unsafe_fn)]
#![deny(clippy::undocumented_unsafe_blocks)]
#![deny(clippy::print_stdout, clippy::print_stderr, clippy::dbg_macro)]

use core::fmt;
use core::mem::{align_of, offset_of, size_of};

/// Version of the Talos ABI contract.
pub const ABI_VERSION: u16 = 1;

/// Magic value stored in every [`MsgHeader`].
pub const MSG_MAGIC: u32 = 0x5441_4C53; // "TALS"
/// Magic value stored in every [`ControlCommand`].
pub const CONTROL_MAGIC: u32 = 0x5441_4C43; // "TALC"

/// Size of [`MsgHeader`] in bytes.
pub const MSG_HEADER_SIZE: usize = 64;
/// Size of the message-specific metadata block that follows [`MsgHeader`] in track B.
pub const META_HEADER_SIZE: usize = 64;
/// Byte offset of the dynamic payload after the metadata block.
pub const DYNAMIC_PAYLOAD_OFFSET: usize = MSG_HEADER_SIZE + META_HEADER_SIZE;

/// Maximum number of inline parameter bytes in [`ParamValue`].
pub const PARAM_BYTES_MAX: usize = 64;

/// Memory backend used for the payload described by a [`MsgHeader`].
#[repr(u8)]
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum MemBackend {
    /// Payload lives inline in iceoryx2 shared memory (v0.1 default).
    #[default]
    ShmInline = 0,
    /// Payload is described by a DMA-BUF file descriptor (reserved for v0.2+).
    DmaBuf = 1,
    /// Payload is described by an NVMM buffer (reserved for v0.2+).
    Nvmm = 2,
}

/// Reserved hardware buffer descriptor carried in the headers.
///
/// For [`MemBackend::ShmInline`] all fields are zero. For future DMA-BUF/NVMM backends,
/// `dma_fd` is transferred out-of-band with `SCM_RIGHTS`; this descriptor only carries the
/// stable metadata needed by the receiver.
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct HwBufferDescriptor {
    /// Logical memory pool identifier.
    pub pool_id: u32,
    /// Slot index inside the pool.
    pub slot_index: u32,
    /// File descriptor for DMA-BUF/NVMM payloads, or `-1` for inline shared memory.
    pub dma_fd: i32,
    /// Backend-specific flags.
    pub flags: u32,
}

/// Fixed 64-byte header at the beginning of every Talos message.
#[repr(C, align(64))]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MsgHeader {
    /// [`MSG_MAGIC`] for a valid message header.
    pub magic: u32,
    /// [`ABI_VERSION`] at the time the message was produced.
    pub version: u16,
    /// Header size; always [`MSG_HEADER_SIZE`].
    pub header_len: u16,
    /// Stable hash of the payload type, generated from the type name.
    pub type_hash: u64,
    /// Monotonically increasing publisher sequence number.
    pub seq: u64,
    /// Sender timestamp from the system-wide monotonic clock, in nanoseconds.
    pub timestamp_ns: u64,
    /// Number of payload bytes following the headers (or fixed payload size).
    pub payload_len: u32,
    /// Identifier of the publishing node.
    pub pub_node_id: u32,
    /// Storage backend for the payload.
    pub mem_backend: MemBackend,
    /// Message flags; reserved for future use.
    pub flags: u8,
    /// Reserved for future header extensions.
    pub reserved0: u16,
    /// Hardware buffer descriptor; zeroed for inline shared memory.
    pub hw_desc: HwBufferDescriptor,
    /// Reserved for future 64-byte header extensions.
    pub reserved1: [u8; 4],
}

impl MsgHeader {
    /// Creates a header with the fixed magic/version/size fields populated.
    pub const fn new(type_hash: u64, seq: u64, timestamp_ns: u64) -> Self {
        Self {
            magic: MSG_MAGIC,
            version: ABI_VERSION,
            header_len: MSG_HEADER_SIZE as u16,
            type_hash,
            seq,
            timestamp_ns,
            payload_len: 0,
            pub_node_id: 0,
            mem_backend: MemBackend::ShmInline,
            flags: 0,
            reserved0: 0,
            hw_desc: HwBufferDescriptor {
                pool_id: 0,
                slot_index: 0,
                dma_fd: -1,
                flags: 0,
            },
            reserved1: [0; 4],
        }
    }
}

impl Default for MsgHeader {
    fn default() -> Self {
        Self::new(0, 0, 0)
    }
}

/// Kind of dynamic-message metadata stored in the 64-byte track B metadata block.
#[repr(u16)]
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum MetaKind {
    /// No metadata / unknown payload.
    #[default]
    Unknown = 0,
    /// Image metadata (`width`, `height`, `stride`, pixel format).
    Image = 1,
    /// Point cloud metadata (`width=points`, `stride=point_stride`).
    PointCloud = 2,
    /// Tensor metadata (`width/height/stride` reinterpreted as dimensions).
    Tensor = 3,
}

/// Lifecycle state of a Talos node.
#[repr(u8)]
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum NodeState {
    /// Ports are being created and cold-path initialization is running.
    #[default]
    Initializing = 0,
    /// Normal hot-path operation.
    Running = 1,
    /// Business callbacks are skipped while ports and hardware weights stay resident.
    Paused = 2,
    /// Input samples are zero-copy forwarded to an output port without business code.
    Bypass = 3,
}

/// Stable error codes shared with C callers.
#[repr(i32)]
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum ErrorCode {
    /// Operation succeeded.
    #[default]
    Ok = 0,
    /// Invalid argument or malformed contract.
    InvalidArgument = 1,
    /// Requested object/topic/node does not exist.
    NotFound = 2,
    /// Memory pool or shared-memory allocation exhausted.
    NoMemory = 3,
    /// Operation timed out.
    Timeout = 4,
    /// Operation is not supported by this build/backend.
    Unsupported = 5,
    /// Resource is temporarily busy.
    Busy = 6,
    /// Internal invariant failure.
    Internal = 7,
}

/// Quality-of-service preset selected by C/C++ callers when creating a port.
///
/// The numeric values are part of the C ABI; new presets may only be appended.
#[repr(i32)]
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum TalosQos {
    /// Latest-sample-wins sensor stream; slow consumers drop frames.
    #[default]
    Sensor = 0,
    /// Latched state retained so late joiners can read it immediately.
    State = 1,
    /// Reliable queue semantics; no silent overflow.
    Command = 2,
}

/// Tag for [`ParamValue`].
#[repr(u8)]
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum ParamKind {
    /// Boolean value stored in `ParamData::as_bool`.
    #[default]
    Bool = 0,
    /// Signed 64-bit value stored in `ParamData::as_i64`.
    I64 = 1,
    /// IEEE-754 `f64` stored in `ParamData::as_f64`.
    F64 = 2,
    /// Inline byte string stored in `ParamData::as_bytes`.
    Bytes = 3,
}

/// Inline parameter storage. The active field is selected by [`ParamValue::kind`].
#[repr(C)]
#[derive(Clone, Copy)]
pub union ParamData {
    /// Boolean payload.
    pub as_bool: u8,
    /// Signed 64-bit payload.
    pub as_i64: i64,
    /// Double-precision payload.
    pub as_f64: f64,
    /// Inline byte payload.
    pub as_bytes: [u8; PARAM_BYTES_MAX],
}

/// Tagged inline parameter value used by the lock-free control plane.
#[repr(C)]
#[derive(Clone, Copy)]
pub struct ParamValue {
    /// Active union field.
    pub kind: ParamKind,
    /// Reserved for future parameter kinds.
    pub reserved: [u8; 7],
    /// Parameter data.
    pub data: ParamData,
}

impl ParamValue {
    /// Creates a boolean parameter.
    pub fn from_bool(value: bool) -> Self {
        Self {
            kind: ParamKind::Bool,
            reserved: [0; 7],
            data: ParamData {
                as_bool: u8::from(value),
            },
        }
    }

    /// Creates an `i64` parameter.
    pub fn from_i64(value: i64) -> Self {
        Self {
            kind: ParamKind::I64,
            reserved: [0; 7],
            data: ParamData { as_i64: value },
        }
    }

    /// Creates an `f64` parameter.
    pub fn from_f64(value: f64) -> Self {
        Self {
            kind: ParamKind::F64,
            reserved: [0; 7],
            data: ParamData { as_f64: value },
        }
    }

    /// Creates an inline byte parameter.
    pub fn from_bytes(value: [u8; PARAM_BYTES_MAX]) -> Self {
        Self {
            kind: ParamKind::Bytes,
            reserved: [0; 7],
            data: ParamData { as_bytes: value },
        }
    }

    /// Returns the boolean value if this parameter is a [`ParamKind::Bool`].
    pub fn as_bool(&self) -> Option<bool> {
        if self.kind != ParamKind::Bool {
            return None;
        }
        // SAFETY: `kind` selects the active union field.
        Some(unsafe { self.data.as_bool != 0 })
    }

    /// Returns the `i64` value if this parameter is a [`ParamKind::I64`].
    pub fn as_i64(&self) -> Option<i64> {
        if self.kind != ParamKind::I64 {
            return None;
        }
        // SAFETY: `kind` selects the active union field.
        Some(unsafe { self.data.as_i64 })
    }

    /// Returns the `f64` value if this parameter is a [`ParamKind::F64`].
    pub fn as_f64(&self) -> Option<f64> {
        if self.kind != ParamKind::F64 {
            return None;
        }
        // SAFETY: `kind` selects the active union field.
        Some(unsafe { self.data.as_f64 })
    }

    /// Returns the inline byte value if this parameter is a [`ParamKind::Bytes`].
    pub fn as_bytes(&self) -> Option<[u8; PARAM_BYTES_MAX]> {
        if self.kind != ParamKind::Bytes {
            return None;
        }
        // SAFETY: `kind` selects the active union field; arrays of u8 have no invalid bits.
        Some(unsafe { self.data.as_bytes })
    }
}

impl Default for ParamValue {
    fn default() -> Self {
        Self::from_bool(false)
    }
}

/// Control-plane operation.
#[repr(u8)]
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum ControlOp {
    /// No operation.
    #[default]
    Noop = 0,
    /// Pause business callbacks.
    Pause = 1,
    /// Resume business callbacks.
    Resume = 2,
    /// Enter zero-copy bypass mode.
    Bypass = 3,
    /// Set a runtime parameter.
    SetParam = 4,
    /// Clear/reset a runtime parameter.
    ClearParam = 5,
}

/// Fixed-size control-plane command.
#[repr(C, align(64))]
#[derive(Clone, Copy)]
pub struct ControlCommand {
    /// [`CONTROL_MAGIC`] for a valid command.
    pub magic: u32,
    /// [`ABI_VERSION`] at the time the command was produced.
    pub version: u16,
    /// Requested operation.
    pub op: ControlOp,
    /// Command flags; reserved for future use.
    pub flags: u8,
    /// Caller-chosen request identifier, echoed in the response.
    pub request_id: u64,
    /// Target node identifier.
    pub node_id: u32,
    /// Parameter identifier for parameter operations.
    pub param_id: u32,
    /// Parameter payload (ignored for non-parameter operations).
    pub value: ParamValue,
    /// Reserved for future command extensions.
    pub reserved: [u8; 32],
}

impl ControlCommand {
    /// Creates a command with the fixed magic/version fields populated.
    pub fn new(op: ControlOp, request_id: u64) -> Self {
        Self {
            magic: CONTROL_MAGIC,
            version: ABI_VERSION,
            op,
            flags: 0,
            request_id,
            node_id: 0,
            param_id: 0,
            value: ParamValue::default(),
            reserved: [0; 32],
        }
    }
}

impl Default for ControlCommand {
    fn default() -> Self {
        Self::new(ControlOp::Noop, 0)
    }
}

impl TypeHash for ControlCommand {
    const TYPE_NAME: &'static str = "talos.abi.ControlCommand";
    const TYPE_HASH: u64 = type_hash("talos.abi.ControlCommand");
}

impl fmt::Debug for ParamValue {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self.kind {
            ParamKind::Bool => formatter
                .debug_tuple("ParamValue::Bool")
                .field(&self.as_bool())
                .finish(),
            ParamKind::I64 => formatter
                .debug_tuple("ParamValue::I64")
                .field(&self.as_i64())
                .finish(),
            ParamKind::F64 => formatter
                .debug_tuple("ParamValue::F64")
                .field(&self.as_f64())
                .finish(),
            ParamKind::Bytes => formatter
                .debug_tuple("ParamValue::Bytes")
                .field(&self.as_bytes().map(|bytes| bytes.len()))
                .finish(),
        }
    }
}

impl fmt::Debug for ControlCommand {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        formatter
            .debug_struct("ControlCommand")
            .field("magic", &self.magic)
            .field("version", &self.version)
            .field("op", &self.op)
            .field("request_id", &self.request_id)
            .field("node_id", &self.node_id)
            .field("param_id", &self.param_id)
            .field("value", &self.value)
            .finish()
    }
}

/// A type with a stable, compile-time hash used in [`MsgHeader::type_hash`].
pub trait TypeHash {
    /// Human-readable, stable type name (also copied into iceoryx2 service attributes).
    const TYPE_NAME: &'static str;
    /// FNV-1a 64-bit hash of [`Self::TYPE_NAME`].
    const TYPE_HASH: u64;
}

/// Marker for fixed-size, strong-typed messages (track A).
///
/// The first field of every implementor must be a [`MsgHeader`]; the accessors below make
/// that contract explicit so the runtime can stamp sequence numbers and timestamps without
/// knowing the concrete message type.
pub trait FixedMsg: TypeHash {
    /// Returns the message header.
    fn header(&self) -> &MsgHeader;
    /// Returns the message header mutably.
    fn header_mut(&mut self) -> &mut MsgHeader;
}

/// Marker for dynamic-slice messages (track B).
///
/// A `DynamicMsg` value is the 64-byte metadata block placed at byte offset
/// [`MSG_HEADER_SIZE`], immediately followed by the raw payload at
/// [`DYNAMIC_PAYLOAD_OFFSET`]. Implementors must be `#[repr(C, align(64))]` with a size of
/// exactly [`META_HEADER_SIZE`].
pub trait DynamicMsg: TypeHash + Copy {
    /// Metadata interpretation used by diagnostics and runtime validation.
    const META_KIND: MetaKind;

    /// Encodes the 64-byte metadata block for placement at offset 64.
    fn meta_bytes(&self) -> [u8; META_HEADER_SIZE]
    where
        Self: Sized,
    {
        debug_assert_eq!(size_of::<Self>(), META_HEADER_SIZE);
        // SAFETY: implementors guarantee a 64-byte `#[repr(C)]` layout; the destination is
        // a byte array with no invalid bit patterns.
        unsafe { core::mem::transmute_copy(self) }
    }

    /// Decodes the 64-byte metadata block.
    fn from_meta_bytes(bytes: &[u8; META_HEADER_SIZE]) -> Self
    where
        Self: Sized,
    {
        debug_assert_eq!(size_of::<Self>(), META_HEADER_SIZE);
        // SAFETY: implementors guarantee a 64-byte `#[repr(C)]` layout and the bytes were
        // produced by the same ABI contract. `read_unaligned` tolerates the byte-array
        // alignment of the source.
        unsafe { core::ptr::read_unaligned(bytes.as_ptr().cast()) }
    }
}

/// FNV-1a 64-bit hash used for stable type names.
pub const fn type_hash(name: &str) -> u64 {
    let bytes = name.as_bytes();
    let mut hash = 0xcbf2_9ce4_8422_2325u64;
    let mut index = 0;
    while index < bytes.len() {
        hash ^= bytes[index] as u64;
        hash = hash.wrapping_mul(0x100_0000_01b3);
        index += 1;
    }
    hash
}

// Compile-time layout contract. These assertions fail the build, not just the test suite.
const _: () = {
    assert!(size_of::<MsgHeader>() == MSG_HEADER_SIZE);
    assert!(align_of::<MsgHeader>() == 64);
    assert!(offset_of!(MsgHeader, magic) == 0);
    assert!(offset_of!(MsgHeader, version) == 4);
    assert!(offset_of!(MsgHeader, header_len) == 6);
    assert!(offset_of!(MsgHeader, type_hash) == 8);
    assert!(offset_of!(MsgHeader, seq) == 16);
    assert!(offset_of!(MsgHeader, timestamp_ns) == 24);
    assert!(offset_of!(MsgHeader, payload_len) == 32);
    assert!(offset_of!(MsgHeader, pub_node_id) == 36);
    assert!(offset_of!(MsgHeader, mem_backend) == 40);
    assert!(offset_of!(MsgHeader, flags) == 41);
    assert!(offset_of!(MsgHeader, reserved0) == 42);
    assert!(offset_of!(MsgHeader, hw_desc) == 44);
    assert!(offset_of!(MsgHeader, reserved1) == 60);
    assert!(size_of::<HwBufferDescriptor>() == 16);
    assert!(align_of::<HwBufferDescriptor>() == 4);
    assert!(offset_of!(HwBufferDescriptor, pool_id) == 0);
    assert!(offset_of!(HwBufferDescriptor, slot_index) == 4);
    assert!(offset_of!(HwBufferDescriptor, dma_fd) == 8);
    assert!(offset_of!(HwBufferDescriptor, flags) == 12);
    assert!(size_of::<ParamData>() == PARAM_BYTES_MAX);
    assert!(size_of::<ParamValue>() == 72);
    assert!(align_of::<ParamValue>() == 8);
    assert!(offset_of!(ParamValue, kind) == 0);
    assert!(offset_of!(ParamValue, reserved) == 1);
    assert!(offset_of!(ParamValue, data) == 8);
    assert!(size_of::<ControlCommand>() == 128);
    assert!(align_of::<ControlCommand>() == 64);
    assert!(offset_of!(ControlCommand, magic) == 0);
    assert!(offset_of!(ControlCommand, request_id) == 8);
    assert!(offset_of!(ControlCommand, node_id) == 16);
    assert!(offset_of!(ControlCommand, param_id) == 20);
    assert!(offset_of!(ControlCommand, value) == 24);
    assert!(offset_of!(ControlCommand, reserved) == 96);
    assert!(size_of::<NodeState>() == 1);
    assert!(size_of::<MetaKind>() == 2);
    assert!(size_of::<MemBackend>() == 1);
    assert!(size_of::<ParamKind>() == 1);
    assert!(size_of::<ControlOp>() == 1);
    assert!(size_of::<ErrorCode>() == 4);
    assert!(size_of::<TalosQos>() == 4);
    assert!(META_HEADER_SIZE == 64);
    assert!(DYNAMIC_PAYLOAD_OFFSET == 128);
};

#[cfg(test)]
mod tests {
    use super::*;
    use core::mem::{align_of, offset_of, size_of};

    #[test]
    fn msg_header_is_exactly_64_bytes_and_aligned() {
        assert_eq!(size_of::<MsgHeader>(), 64);
        assert_eq!(align_of::<MsgHeader>(), 64);
        assert_eq!(offset_of!(MsgHeader, magic), 0);
        assert_eq!(offset_of!(MsgHeader, version), 4);
        assert_eq!(offset_of!(MsgHeader, header_len), 6);
        assert_eq!(offset_of!(MsgHeader, type_hash), 8);
        assert_eq!(offset_of!(MsgHeader, seq), 16);
        assert_eq!(offset_of!(MsgHeader, timestamp_ns), 24);
        assert_eq!(offset_of!(MsgHeader, payload_len), 32);
        assert_eq!(offset_of!(MsgHeader, pub_node_id), 36);
        assert_eq!(offset_of!(MsgHeader, mem_backend), 40);
        assert_eq!(offset_of!(MsgHeader, flags), 41);
        assert_eq!(offset_of!(MsgHeader, hw_desc), 44);
        assert_eq!(offset_of!(MsgHeader, reserved1), 60);
    }

    #[test]
    fn hardware_descriptor_is_16_bytes() {
        assert_eq!(size_of::<HwBufferDescriptor>(), 16);
        assert_eq!(align_of::<HwBufferDescriptor>(), 4);
        assert_eq!(offset_of!(HwBufferDescriptor, pool_id), 0);
        assert_eq!(offset_of!(HwBufferDescriptor, slot_index), 4);
        assert_eq!(offset_of!(HwBufferDescriptor, dma_fd), 8);
        assert_eq!(offset_of!(HwBufferDescriptor, flags), 12);
    }

    #[test]
    fn parameter_value_is_72_bytes() {
        assert_eq!(size_of::<ParamValue>(), 72);
        assert_eq!(align_of::<ParamValue>(), 8);
        assert_eq!(offset_of!(ParamValue, kind), 0);
        assert_eq!(offset_of!(ParamValue, reserved), 1);
        assert_eq!(offset_of!(ParamValue, data), 8);
        assert_eq!(size_of::<ParamData>(), 64);
    }

    #[test]
    fn control_command_is_128_bytes_and_aligned() {
        assert_eq!(size_of::<ControlCommand>(), 128);
        assert_eq!(align_of::<ControlCommand>(), 64);
        assert_eq!(offset_of!(ControlCommand, magic), 0);
        assert_eq!(offset_of!(ControlCommand, request_id), 8);
        assert_eq!(offset_of!(ControlCommand, node_id), 16);
        assert_eq!(offset_of!(ControlCommand, value), 24);
        assert_eq!(offset_of!(ControlCommand, reserved), 96);
    }

    #[test]
    fn parameter_values_are_tagged() {
        let value = ParamValue::from_i64(-42);
        assert_eq!(value.as_i64(), Some(-42));
        assert_eq!(value.as_bool(), None);
        assert_eq!(value.as_f64(), None);
        assert_eq!(value.as_bytes(), None);

        let bytes = [7u8; PARAM_BYTES_MAX];
        assert_eq!(ParamValue::from_bytes(bytes).as_bytes(), Some(bytes));
        assert_eq!(ParamValue::from_bool(true).as_bool(), Some(true));
        assert_eq!(ParamValue::from_f64(1.5).as_f64(), Some(1.5));
    }

    #[test]
    fn type_hash_is_stable_and_distinct() {
        assert_eq!(type_hash("talos.msgs.Imu"), type_hash("talos.msgs.Imu"));
        assert_ne!(
            type_hash("talos.msgs.Imu"),
            type_hash("talos.msgs.Odometry")
        );
        assert_ne!(type_hash("talos.msgs.Imu"), 0);
    }

    #[test]
    fn constructors_set_contract_metadata() {
        let header = MsgHeader::new(0x1234, 7, 99);
        assert_eq!(header.magic, MSG_MAGIC);
        assert_eq!(header.version, ABI_VERSION);
        assert_eq!(header.header_len, MSG_HEADER_SIZE as u16);
        assert_eq!(header.type_hash, 0x1234);
        assert_eq!(header.seq, 7);
        assert_eq!(header.timestamp_ns, 99);
        assert_eq!(header.mem_backend, MemBackend::ShmInline);

        let command = ControlCommand::new(ControlOp::Pause, 3);
        assert_eq!(command.magic, CONTROL_MAGIC);
        assert_eq!(command.op, ControlOp::Pause);
        assert_eq!(command.request_id, 3);
    }

    #[test]
    fn enum_abi_sizes_are_stable() {
        assert_eq!(size_of::<NodeState>(), 1);
        assert_eq!(size_of::<MetaKind>(), 2);
        assert_eq!(size_of::<MemBackend>(), 1);
        assert_eq!(size_of::<ParamKind>(), 1);
        assert_eq!(size_of::<ControlOp>(), 1);
        assert_eq!(size_of::<ErrorCode>(), 4);
        assert_eq!(size_of::<TalosQos>(), 4);
    }
}
