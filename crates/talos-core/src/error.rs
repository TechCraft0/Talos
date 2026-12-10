//! Talos core error type.

/// Result alias used across the runtime.
pub type Result<T, E = Error> = core::result::Result<T, E>;

/// Errors produced by the L1 runtime.
///
/// Non-exhaustive so future runtime errors can be added without breaking callers.
#[non_exhaustive]
#[derive(Debug, thiserror::Error)]
pub enum Error {
    /// iceoryx2 operation failed.
    #[error("iceoryx2: {0}")]
    Ipc(String),
    /// A service or port name is not a valid iceoryx2 semantic string.
    #[error("invalid name `{0}`")]
    InvalidName(String),
    /// The requested publisher/subscription id does not exist.
    #[error("unknown port id {0}")]
    UnknownPort(usize),
    /// The two endpoints do not carry the same `type_hash`.
    #[error("type hash mismatch: input {input:#x} != output {output:#x}")]
    TypeMismatch {
        /// Input message type hash.
        input: u64,
        /// Output message type hash.
        output: u64,
    },
    /// A dynamic payload exceeds `u32::MAX` bytes.
    #[error("payload length {0} exceeds the 32-bit ABI limit")]
    PayloadTooLarge(usize),
    /// The shared-memory payload base was not 64-byte aligned.
    #[error("payload base {0:#x} is not 64-byte aligned")]
    Misaligned(usize),
    /// A fixed message's header is not at offset 0.
    #[error("fixed message header offset violation")]
    HeaderLayout,
    /// An operation is invalid in the current lifecycle state.
    #[error("operation not allowed in state {0:?}")]
    InvalidState(talos_abi::NodeState),
    /// The node has no registered tick timer.
    #[error("node is not initialized")]
    NotInitialized,
    /// A blocking wait timed out.
    #[error("wait timed out")]
    Timeout,
}
