//! Zero-copy transport: Talos ABI stamping on top of iceoryx2 publish-subscribe ports.
//!
//! Track A uses `loan_uninit()` on a `#[repr(transparent)]` `Wire<T>` wrapper. The wrapper
//! exists only to satisfy iceoryx2's foreign-trait rules: the shared-memory bytes are exactly
//! the bytes of `T`, whose first field is `MsgHeader`. Track B uses `loan_slice_uninit()` on
//! `[u8]` and writes `MsgHeader | 64-byte metadata | payload` with the service configured for
//! 64-byte payload alignment.
//!
//! **HOT PATH** — this module runs on every loan/publish. No heap allocation, no I/O and no
//! logging here; `tests/zero_alloc.rs` is the enforcement gate.

use core::fmt;
use core::mem::size_of;
use core::ptr;

use iceoryx2::port::listener::Listener;
use iceoryx2::port::notifier::Notifier;
use iceoryx2::prelude::*;
use iceoryx2::service::attribute::{AttributeKey, AttributeValue, AttributeVerifier};
use iceoryx2::service::ipc;

use talos_abi::{
    DynamicMsg, FixedMsg, MsgHeader, TypeHash, DYNAMIC_PAYLOAD_OFFSET, META_HEADER_SIZE,
    MSG_HEADER_SIZE,
};

use crate::error::{Error, Result};

/// Shared-memory wrapper that gives iceoryx2 a locally-defined `ZeroCopySend` type while
/// keeping the payload layout identical to `T`.
#[repr(transparent)]
pub struct Wire<T>(pub T);

impl<T: fmt::Debug> fmt::Debug for Wire<T> {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        self.0.fmt(formatter)
    }
}

// SAFETY: `Wire<T>` is `#[repr(transparent)]` over a self-contained `T` that the Talos ABI
// requires to be `#[repr(C)]` with no pointers, references or handles.
unsafe impl<T: TypeHash + 'static> ZeroCopySend for Wire<T> {
    unsafe fn type_name() -> &'static str {
        // Fixed topics identify their payload by the stable Talos type name so that
        // FFI-created topics (`talos_pub_create_fixed`) and Rust ports agree byte-for-byte.
        T::TYPE_NAME
    }
}

/// Transport quality-of-service preset.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Qos {
    /// Latest-sample-wins; slow consumers drop frames instead of applying backpressure.
    Sensor,
    /// Latest state retained so late joiners can read it immediately.
    State,
    /// Reliable queue semantics; no silent overflow.
    Command,
}

impl Qos {
    fn history_size(self) -> usize {
        match self {
            Qos::Sensor => 1,
            Qos::State => 1,
            Qos::Command => 8,
        }
    }

    fn buffer_size(self) -> usize {
        match self {
            Qos::Sensor => 1,
            Qos::State => 1,
            Qos::Command => 16,
        }
    }

    fn history_request(self) -> usize {
        match self {
            Qos::State => 1,
            _ => 0,
        }
    }

    fn safe_overflow(self) -> bool {
        !matches!(self, Qos::Command)
    }
}

fn ipc_error(error: impl fmt::Display) -> Error {
    Error::Ipc(error.to_string())
}

pub(crate) fn service_name(name: &str) -> Result<ServiceName> {
    ServiceName::new(name).map_err(|_| Error::InvalidName(name.to_owned()))
}

pub(crate) fn event_name(topic: &str) -> Result<ServiceName> {
    service_name(&format!("{topic}/_talos_notify"))
}

pub(crate) fn service_attributes(type_name: &str, type_hash: u64) -> Result<AttributeVerifier> {
    let name_key = AttributeKey::new(b"talos.type_name").map_err(ipc_error)?;
    let hash_key = AttributeKey::new(b"talos.type_hash").map_err(ipc_error)?;
    let name_value = AttributeValue::new(type_name.as_bytes()).map_err(ipc_error)?;
    let hash_text = format!("{type_hash:#018x}");
    let hash_value = AttributeValue::new(hash_text.as_bytes()).map_err(ipc_error)?;
    AttributeVerifier::new()
        .require(&name_key, &name_value)
        .map_err(ipc_error)?
        .require(&hash_key, &hash_value)
        .map_err(ipc_error)
}

pub(crate) fn monotonic_ns() -> u64 {
    let mut timespec = libc::timespec {
        tv_sec: 0,
        tv_nsec: 0,
    };
    // SAFETY: `timespec` is a valid out-pointer for `clock_gettime`.
    unsafe {
        libc::clock_gettime(libc::CLOCK_MONOTONIC, &mut timespec);
    }
    (timespec.tv_sec as u64)
        .wrapping_mul(1_000_000_000)
        .wrapping_add(timespec.tv_nsec as u64)
}

fn stamp(header: &mut MsgHeader, type_hash: u64, seq: u64, payload_len: usize, node_id: u32) {
    header.magic = talos_abi::MSG_MAGIC;
    header.version = talos_abi::ABI_VERSION;
    header.header_len = MSG_HEADER_SIZE as u16;
    header.type_hash = type_hash;
    header.seq = seq;
    header.timestamp_ns = monotonic_ns();
    header.payload_len = payload_len as u32;
    header.pub_node_id = node_id;
    header.mem_backend = talos_abi::MemBackend::ShmInline;
    header.hw_desc.dma_fd = -1;
}

fn check_alignment(pointer: *const u8) -> Result<()> {
    if (pointer as usize).is_multiple_of(64) {
        Ok(())
    } else {
        Err(Error::Misaligned(pointer as usize))
    }
}

/// Fixed-size (track A) publisher.
pub struct Publisher<T: FixedMsg + Copy + fmt::Debug + 'static> {
    inner: iceoryx2::port::publisher::Publisher<ipc::Service, Wire<T>, ()>,
    notifier: Notifier<ipc::Service>,
    node_id: u32,
    seq: u64,
}

impl<T: FixedMsg + Copy + fmt::Debug + 'static> Publisher<T> {
    /// Creates or opens the topic and its companion notification service.
    pub fn create(
        node: &iceoryx2::node::Node<ipc::Service>,
        topic: &str,
        qos: Qos,
        node_id: u32,
    ) -> Result<Self> {
        let name = service_name(topic)?;
        let attributes = service_attributes(T::TYPE_NAME, T::TYPE_HASH)?;
        let service = node
            .service_builder(&name)
            .publish_subscribe::<Wire<T>>()
            .payload_alignment(Alignment::ALIGN_64)
            .history_size(qos.history_size())
            .subscriber_max_buffer_size(qos.buffer_size())
            .enable_safe_overflow(qos.safe_overflow())
            .open_or_create_with_attributes(&attributes)
            .map_err(ipc_error)?;
        let inner = service.publisher_builder().create().map_err(ipc_error)?;
        let event = node
            .service_builder(&event_name(topic)?)
            .event()
            .open_or_create()
            .map_err(ipc_error)?;
        let notifier = event.notifier_builder().create().map_err(ipc_error)?;
        Ok(Self {
            inner,
            notifier,
            node_id,
            seq: 0,
        })
    }

    /// Sends one fixed-size sample, stamping the Talos header.
    pub fn send(&mut self, message: &T) -> Result<()> {
        let mut payload = *message;
        stamp(
            payload.header_mut(),
            T::TYPE_HASH,
            self.seq,
            size_of::<T>().saturating_sub(MSG_HEADER_SIZE),
            self.node_id,
        );
        let sample = self.inner.loan_uninit().map_err(ipc_error)?;
        let sample = sample.write_payload(Wire(payload));
        sample.send().map_err(ipc_error)?;
        self.seq = self.seq.wrapping_add(1);
        self.notifier.notify().map_err(ipc_error)?;
        Ok(())
    }

    /// Forwards raw fixed-size bytes (used by `Bypass`) and re-stamps the header.
    pub fn forward(&mut self, raw: &[u8]) -> Result<()> {
        if raw.len() != size_of::<T>() {
            return Err(Error::PayloadTooLarge(raw.len()));
        }
        // SAFETY: length checked above and the source is the exact fixed message layout.
        let message = unsafe { ptr::read_unaligned(raw.as_ptr().cast::<T>()) };
        self.send(&message)
    }

    /// Type hash published by this port.
    pub fn type_hash(&self) -> u64 {
        T::TYPE_HASH
    }
}

/// Dynamic (track B) publisher.
pub struct DynamicPublisher<M: DynamicMsg + 'static> {
    inner: iceoryx2::port::publisher::Publisher<ipc::Service, [u8], ()>,
    notifier: Notifier<ipc::Service>,
    node_id: u32,
    seq: u64,
    _message: core::marker::PhantomData<M>,
}

impl<M: DynamicMsg + fmt::Debug + 'static> DynamicPublisher<M> {
    /// Creates or opens a variable-slice topic with explicit 64-byte payload alignment.
    pub fn create(
        node: &iceoryx2::node::Node<ipc::Service>,
        topic: &str,
        qos: Qos,
        node_id: u32,
    ) -> Result<Self> {
        let name = service_name(topic)?;
        let attributes = service_attributes(M::TYPE_NAME, M::TYPE_HASH)?;
        let service = node
            .service_builder(&name)
            .publish_subscribe::<[u8]>()
            .payload_alignment(Alignment::ALIGN_64)
            .history_size(qos.history_size())
            .subscriber_max_buffer_size(qos.buffer_size())
            .enable_safe_overflow(qos.safe_overflow())
            .open_or_create_with_attributes(&attributes)
            .map_err(ipc_error)?;
        let inner = service
            .publisher_builder()
            .initial_max_slice_len(128)
            .allocation_strategy(AllocationStrategy::PowerOfTwo)
            .create()
            .map_err(ipc_error)?;
        let event = node
            .service_builder(&event_name(topic)?)
            .event()
            .open_or_create()
            .map_err(ipc_error)?;
        let notifier = event.notifier_builder().create().map_err(ipc_error)?;
        Ok(Self {
            inner,
            notifier,
            node_id,
            seq: 0,
            _message: core::marker::PhantomData,
        })
    }

    /// Sends `metadata + payload` into one freshly loaned shared-memory slice.
    pub fn send(&mut self, metadata: &M, payload: &[u8]) -> Result<()> {
        let total = DYNAMIC_PAYLOAD_OFFSET
            .checked_add(payload.len())
            .ok_or(Error::PayloadTooLarge(payload.len()))?;
        let mut sample = self.inner.loan_slice_uninit(total).map_err(ipc_error)?;
        let destination = sample.payload_mut().as_mut_ptr().cast::<u8>();
        check_alignment(destination)?;
        // SAFETY: the loaned slice is exactly `total` bytes, 64-byte aligned and uninitialized.
        unsafe {
            let mut header = MsgHeader::new(M::TYPE_HASH, self.seq, 0);
            stamp(
                &mut header,
                M::TYPE_HASH,
                self.seq,
                payload.len(),
                self.node_id,
            );
            ptr::copy_nonoverlapping(
                metadata.meta_bytes().as_ptr(),
                destination.add(MSG_HEADER_SIZE),
                META_HEADER_SIZE,
            );
            if !payload.is_empty() {
                ptr::copy_nonoverlapping(
                    payload.as_ptr(),
                    destination.add(DYNAMIC_PAYLOAD_OFFSET),
                    payload.len(),
                );
            }
            // Stamp the publish timestamp after the producer-side copy: subscribers measure
            // "commit -> zero-copy view" latency, not the producer's memcpy cost.
            header.timestamp_ns = monotonic_ns();
            ptr::write_unaligned(destination.cast::<MsgHeader>(), header);
            let sample = sample.assume_init();
            sample.send().map_err(ipc_error)?;
        }
        self.seq = self.seq.wrapping_add(1);
        self.notifier.notify().map_err(ipc_error)?;
        Ok(())
    }

    /// Forwards a complete `MsgHeader | metadata | payload` image (used by `Bypass`).
    pub fn forward(&mut self, raw: &[u8]) -> Result<()> {
        if raw.len() < DYNAMIC_PAYLOAD_OFFSET {
            return Err(Error::PayloadTooLarge(raw.len()));
        }
        let payload = &raw[DYNAMIC_PAYLOAD_OFFSET..];
        let mut sample = self.inner.loan_slice_uninit(raw.len()).map_err(ipc_error)?;
        let destination = sample.payload_mut().as_mut_ptr().cast::<u8>();
        check_alignment(destination)?;
        // SAFETY: total length equals `raw.len()`, destination is 64-byte aligned memory.
        unsafe {
            let mut header = MsgHeader::new(M::TYPE_HASH, self.seq, 0);
            stamp(
                &mut header,
                M::TYPE_HASH,
                self.seq,
                payload.len(),
                self.node_id,
            );
            ptr::copy_nonoverlapping(
                raw.as_ptr().add(MSG_HEADER_SIZE),
                destination.add(MSG_HEADER_SIZE),
                raw.len() - MSG_HEADER_SIZE,
            );
            header.timestamp_ns = monotonic_ns();
            ptr::write_unaligned(destination.cast::<MsgHeader>(), header);
            let sample = sample.assume_init();
            sample.send().map_err(ipc_error)?;
        }
        self.seq = self.seq.wrapping_add(1);
        self.notifier.notify().map_err(ipc_error)?;
        Ok(())
    }

    /// Type hash published by this port.
    pub fn type_hash(&self) -> u64 {
        M::TYPE_HASH
    }
}

/// Fixed-size subscriber plus its event-driven wake-up listener.
pub struct Subscriber<T: FixedMsg + Copy + fmt::Debug + 'static> {
    inner: iceoryx2::port::subscriber::Subscriber<ipc::Service, Wire<T>, ()>,
    listener: &'static Listener<ipc::Service>,
}

impl<T: FixedMsg + Copy + fmt::Debug + 'static> Subscriber<T> {
    /// Creates or opens a subscription and leaks its listener for `WaitSet` attachment.
    pub fn create(
        node: &iceoryx2::node::Node<ipc::Service>,
        topic: &str,
        qos: Qos,
    ) -> Result<Self> {
        let name = service_name(topic)?;
        let attributes = service_attributes(T::TYPE_NAME, T::TYPE_HASH)?;
        let service = node
            .service_builder(&name)
            .publish_subscribe::<Wire<T>>()
            .payload_alignment(Alignment::ALIGN_64)
            .history_size(qos.history_size())
            .subscriber_max_buffer_size(qos.buffer_size())
            .enable_safe_overflow(qos.safe_overflow())
            .open_or_create_with_attributes(&attributes)
            .map_err(ipc_error)?;
        let inner = service
            .subscriber_builder()
            .buffer_size(qos.buffer_size())
            .history_request(qos.history_request())
            .create()
            .map_err(ipc_error)?;
        let event = node
            .service_builder(&event_name(topic)?)
            .event()
            .open_or_create()
            .map_err(ipc_error)?;
        let listener = Box::leak(Box::new(
            event.listener_builder().create().map_err(ipc_error)?,
        ));
        Ok(Self { inner, listener })
    }

    /// Returns true when at least one sample is queued.
    pub fn has_samples(&self) -> Result<bool> {
        self.inner.has_samples().map_err(ipc_error)
    }

    /// Receives the next sample, if any.
    pub fn receive(&self) -> Result<Option<iceoryx2::sample::Sample<ipc::Service, Wire<T>, ()>>> {
        self.inner.receive().map_err(ipc_error)
    }

    /// Drains the notification counter so the `WaitSet` stops reporting this attachment.
    pub fn drain_notifications(&self) {
        let _ = self.listener.try_wait(|_| {});
    }

    /// The leaked listener used for `WaitSet` attachment.
    pub fn listener(&self) -> &'static Listener<ipc::Service> {
        self.listener
    }

    /// Type hash accepted by this subscription.
    pub fn type_hash(&self) -> u64 {
        T::TYPE_HASH
    }
}

/// Dynamic-slice subscriber plus its event-driven wake-up listener.
pub struct DynamicSubscriber<M: DynamicMsg + fmt::Debug + 'static> {
    inner: iceoryx2::port::subscriber::Subscriber<ipc::Service, [u8], ()>,
    listener: &'static Listener<ipc::Service>,
    _message: core::marker::PhantomData<M>,
}

impl<M: DynamicMsg + fmt::Debug + 'static> DynamicSubscriber<M> {
    /// Creates or opens a dynamic subscription with 64-byte payload alignment.
    pub fn create(
        node: &iceoryx2::node::Node<ipc::Service>,
        topic: &str,
        qos: Qos,
    ) -> Result<Self> {
        let name = service_name(topic)?;
        let attributes = service_attributes(M::TYPE_NAME, M::TYPE_HASH)?;
        let service = node
            .service_builder(&name)
            .publish_subscribe::<[u8]>()
            .payload_alignment(Alignment::ALIGN_64)
            .history_size(qos.history_size())
            .subscriber_max_buffer_size(qos.buffer_size())
            .enable_safe_overflow(qos.safe_overflow())
            .open_or_create_with_attributes(&attributes)
            .map_err(ipc_error)?;
        let inner = service
            .subscriber_builder()
            .buffer_size(qos.buffer_size())
            .history_request(qos.history_request())
            .create()
            .map_err(ipc_error)?;
        let event = node
            .service_builder(&event_name(topic)?)
            .event()
            .open_or_create()
            .map_err(ipc_error)?;
        let listener = Box::leak(Box::new(
            event.listener_builder().create().map_err(ipc_error)?,
        ));
        Ok(Self {
            inner,
            listener,
            _message: core::marker::PhantomData,
        })
    }

    /// Returns true when at least one dynamic sample is queued.
    pub fn has_samples(&self) -> Result<bool> {
        self.inner.has_samples().map_err(ipc_error)
    }

    /// Receives the next complete `MsgHeader | metadata | payload` image.
    pub fn receive(&self) -> Result<Option<iceoryx2::sample::Sample<ipc::Service, [u8], ()>>> {
        self.inner.receive().map_err(ipc_error)
    }

    /// Drains the notification counter so the `WaitSet` stops reporting this attachment.
    pub fn drain_notifications(&self) {
        let _ = self.listener.try_wait(|_| {});
    }

    /// The leaked listener used for `WaitSet` attachment.
    pub fn listener(&self) -> &'static Listener<ipc::Service> {
        self.listener
    }

    /// Type hash accepted by this subscription.
    pub fn type_hash(&self) -> u64 {
        M::TYPE_HASH
    }
}
