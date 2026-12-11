//! Type-agnostic byte transport.
//!
//! The FFI layer may not link `iceoryx2` directly and must not know any concrete message
//! schema. This module exposes the iceoryx2 publish-subscribe gateway in terms of raw
//! bytes: it re-injects the exact payload/user-header type details found in the service
//! registry and hands out byte slices, so both fixed-size (`Wire<T>`) and dynamic (`[u8]`)
//! Talos topics can be opened without linking `talos-msgs`.
//!
//! Loan/send never copies the payload: [`ByteLoan`] exposes the shared-memory bytes in
//! place and [`BytePublisher::commit`] only publishes the already-loaned chunk.

use core::fmt;
use core::mem::{size_of, MaybeUninit};
use core::slice;
use std::time::{Duration, Instant};

use iceoryx2::port::listener::Listener;
use iceoryx2::port::publisher::Publisher;
use iceoryx2::port::subscriber::Subscriber;
use iceoryx2::prelude::*;
use iceoryx2::sample::Sample;
use iceoryx2::sample_mut_uninit::SampleMutUninit;
use iceoryx2::service::attribute::{AttributeKey, AttributeValue, AttributeVerifier};
use iceoryx2::service::ipc;
use iceoryx2::service::marker::{CustomHeaderMarker, CustomPayloadMarker};
use iceoryx2::service::static_config::message_type_details::{
    MessageTypeDetails, TypeDetail, TypeVariant,
};
use talos_abi::{MsgHeader, DYNAMIC_PAYLOAD_OFFSET, MSG_HEADER_SIZE, MSG_MAGIC};

use crate::error::{Error, Result};
use crate::transport::{monotonic_ns, Qos};

/// Service attribute carrying the stable Talos type name.
pub const ATTR_TYPE_NAME: &str = "talos.type_name";
/// Service attribute carrying the stable Talos type hash (`#018x` formatted).
pub const ATTR_TYPE_HASH: &str = "talos.type_hash";

/// Type name used when this layer creates a dynamic byte topic.
pub const BYTE_PAYLOAD_TYPE_NAME: &str = "[u8]";
/// Type name used for the (always empty) iceoryx2 user header block.
pub const EMPTY_USER_HEADER_TYPE_NAME: &str = "()";

/// Snapshot of the two ABI type blocks describing one live topic.
#[derive(Debug, Clone, Copy)]
pub struct TypeDetails {
    /// Payload block (`Wire<T>` for fixed messages, `[u8]` for dynamic ones).
    pub payload: TypeDetail,
    /// iceoryx2 user header block (empty for Talos topics).
    pub user_header: TypeDetail,
}

impl TypeDetails {
    /// Captures the details from an iceoryx2 static configuration.
    pub fn from_message_type_details(details: &MessageTypeDetails) -> Self {
        Self {
            payload: details.payload,
            user_header: details.user_header,
        }
    }

    /// Builds the details of a dynamic byte topic with an explicit payload alignment.
    pub fn dynamic(payload_alignment: usize) -> Result<Self> {
        let payload = TypeDetail::__internal_new_from_parts(
            TypeVariant::Dynamic,
            BYTE_PAYLOAD_TYPE_NAME,
            1,
            payload_alignment,
        )
        .map_err(|error| Error::Ipc(format!("{error:?}")))?;
        let user_header = TypeDetail::__internal_new_from_parts(
            TypeVariant::FixedSize,
            EMPTY_USER_HEADER_TYPE_NAME,
            0,
            1,
        )
        .map_err(|error| Error::Ipc(format!("{error:?}")))?;
        Ok(Self {
            payload,
            user_header,
        })
    }

    /// Builds the details of a fixed-size byte topic with an explicit payload size.
    ///
    /// `type_name` must be the stable Talos type name of the message (`T::TYPE_NAME` for
    /// `Publisher<T>`), because iceoryx2 verifies payload type names when a typed Rust port
    /// opens a topic created through the FFI.
    pub fn fixed(type_name: &str, payload_size: usize, payload_alignment: usize) -> Result<Self> {
        let payload = TypeDetail::__internal_new_from_parts(
            TypeVariant::FixedSize,
            type_name,
            payload_size,
            payload_alignment,
        )
        .map_err(|error| Error::Ipc(format!("{error:?}")))?;
        let user_header = TypeDetail::__internal_new_from_parts(
            TypeVariant::FixedSize,
            EMPTY_USER_HEADER_TYPE_NAME,
            0,
            1,
        )
        .map_err(|error| Error::Ipc(format!("{error:?}")))?;
        Ok(Self {
            payload,
            user_header,
        })
    }

    /// Payload type variant.
    pub fn payload_variant(&self) -> TypeVariant {
        self.payload.variant()
    }

    /// Payload byte size reported by the service registry.
    pub fn payload_size(&self) -> usize {
        self.payload.size()
    }

    /// Payload alignment reported by the service registry.
    pub fn payload_alignment(&self) -> usize {
        self.payload.alignment()
    }

    /// Returns true when the payload is a runtime-sized byte slice.
    pub fn is_dynamic(&self) -> bool {
        matches!(self.payload.variant(), TypeVariant::Dynamic)
    }

    fn rebuild(&self) -> Result<(TypeDetail, TypeDetail)> {
        let payload = TypeDetail::__internal_new_from_parts(
            self.payload.variant(),
            &format!("{}", self.payload.type_name()),
            self.payload.size(),
            self.payload.alignment(),
        )
        .map_err(|error| Error::Ipc(format!("{error:?}")))?;
        let user_header = TypeDetail::__internal_new_from_parts(
            self.user_header.variant(),
            &format!("{}", self.user_header.type_name()),
            self.user_header.size(),
            self.user_header.alignment(),
        )
        .map_err(|error| Error::Ipc(format!("{error:?}")))?;
        Ok((payload, user_header))
    }
}

/// Scans the iceoryx2 registry for the type details of one topic.
///
/// Returns `Ok(None)` when no live publish-subscribe service with that name exists.
pub fn find_type_details(
    _node: &iceoryx2::node::Node<ipc::Service>,
    topic: &str,
) -> Result<Option<TypeDetails>> {
    let mut found = None;
    ipc::Service::list(Config::global_config(), |details| {
        if !matches!(
            details.static_details.messaging_pattern(),
            iceoryx2::service::static_config::messaging_pattern::MessagingPattern::PublishSubscribe(
                _
            )
        ) {
            return CallbackProgression::Continue;
        }
        if format!("{}", details.static_details.name()) != topic {
            return CallbackProgression::Continue;
        }
        let static_config = details.static_details.publish_subscribe();
        found = Some(TypeDetails::from_message_type_details(
            static_config.message_type_details(),
        ));
        CallbackProgression::Stop
    })
    .map_err(|error| Error::Ipc(error.to_string()))?;
    Ok(found)
}

/// Reads the `talos.type_name` attribute of one topic without creating a node.
pub fn discover_type_name(topic: &str) -> Result<Option<String>> {
    let key = AttributeKey::new(ATTR_TYPE_NAME.as_bytes())
        .map_err(|error| Error::Ipc(error.to_string()))?;
    let mut found = None;
    ipc::Service::list(Config::global_config(), |details| {
        if !matches!(
            details.static_details.messaging_pattern(),
            iceoryx2::service::static_config::messaging_pattern::MessagingPattern::PublishSubscribe(
                _
            )
        ) {
            return CallbackProgression::Continue;
        }
        if format!("{}", details.static_details.name()) != topic {
            return CallbackProgression::Continue;
        }
        if let Some(value) = details.static_details.attributes().key_value(&key, 0) {
            found = Some(format!("{value}"));
            return CallbackProgression::Stop;
        }
        CallbackProgression::Continue
    })
    .map_err(|error| Error::Ipc(error.to_string()))?;
    Ok(found)
}

/// Reads the `talos.type_name` attribute of one topic.
pub fn find_type_name(
    _node: &iceoryx2::node::Node<ipc::Service>,
    topic: &str,
) -> Result<Option<String>> {
    discover_type_name(topic)
}

fn talos_attributes(type_name: &str, type_hash: u64) -> Result<AttributeVerifier> {
    let name_key = AttributeKey::new(ATTR_TYPE_NAME.as_bytes())
        .map_err(|error| Error::Ipc(error.to_string()))?;
    let hash_key = AttributeKey::new(ATTR_TYPE_HASH.as_bytes())
        .map_err(|error| Error::Ipc(error.to_string()))?;
    let name_value =
        AttributeValue::new(type_name.as_bytes()).map_err(|error| Error::Ipc(error.to_string()))?;
    let hash_text = format!("{type_hash:#018x}");
    let hash_value =
        AttributeValue::new(hash_text.as_bytes()).map_err(|error| Error::Ipc(error.to_string()))?;
    AttributeVerifier::new()
        .require(&name_key, &name_value)
        .map_err(|error| Error::Ipc(error.to_string()))?
        .require(&hash_key, &hash_value)
        .map_err(|error| Error::Ipc(error.to_string()))
}

/// Type-agnostic subscriber that yields raw ABI bytes.
pub struct ByteSubscriber {
    inner: Subscriber<ipc::Service, [CustomPayloadMarker], ()>,
    listener: Listener<ipc::Service>,
    details: TypeDetails,
}

impl ByteSubscriber {
    /// Opens an existing topic; fails with [`Error::InvalidName`] when it does not exist.
    pub fn open(node: &iceoryx2::node::Node<ipc::Service>, topic: &str, qos: Qos) -> Result<Self> {
        let details = find_type_details(node, topic)?
            .ok_or_else(|| Error::InvalidName(format!("topic {topic:?} is not available")))?;
        let name = ServiceName::new(topic).map_err(|_| Error::InvalidName(topic.to_owned()))?;
        let (payload, _) = details.rebuild()?;
        let alignment = Alignment::new(details.payload_alignment()).unwrap_or(Alignment::ALIGN_1);
        // SAFETY: `details` was read from the registry of this exact topic, so the rebuilt
        // payload type and alignment match the publisher; skipping the type-definition
        // verification is the documented iceoryx2 escape hatch for type-agnostic transports.
        let service = unsafe {
            node.service_builder(&name)
                .publish_subscribe::<[CustomPayloadMarker]>()
                .payload_alignment(alignment)
                .__internal_set_payload_type_details(&payload)
                .__internal_skip_type_definition_verification()
                .open()
        }
        .map_err(|error| Error::Ipc(error.to_string()))?;
        let inner = service
            .subscriber_builder()
            .buffer_size(qos_buffer_size(qos))
            .history_request(qos_history_request(qos))
            .create()
            .map_err(|error| Error::Ipc(error.to_string()))?;
        let event = node
            .service_builder(&crate::transport::event_name(topic)?)
            .event()
            .open_or_create()
            .map_err(|error| Error::Ipc(error.to_string()))?;
        let listener = event
            .listener_builder()
            .create()
            .map_err(|error| Error::Ipc(error.to_string()))?;
        Ok(Self {
            inner,
            listener,
            details,
        })
    }

    /// Receives the next sample without blocking.
    pub fn receive(&self) -> Result<Option<RawSample>> {
        let sample = self
            .inner
            .receive()
            .map_err(|error| Error::Ipc(error.to_string()))?;
        Ok(sample.map(|sample| RawSample {
            sample,
            dynamic: self.details.is_dynamic(),
        }))
    }

    /// Blocks (with short sleeps) until one sample arrives or `timeout_ms` elapses.
    pub fn take(&self, timeout_ms: u32) -> Result<Option<RawSample>> {
        self.take_timeout(timeout_ms as u64)
    }

    /// Event-driven receive: `0` polls once, `u64::MAX` blocks forever, any other value waits
    /// up to that many milliseconds without the 1 ms polling floor of [`Self::take`].
    pub fn take_timeout(&self, timeout_ms: u64) -> Result<Option<RawSample>> {
        if let Some(sample) = self.receive()? {
            return Ok(Some(sample));
        }
        if timeout_ms == 0 {
            return Ok(None);
        }
        if timeout_ms == u64::MAX {
            loop {
                if self.wait(Duration::MAX)? {
                    return Ok(None);
                }
                if let Some(sample) = self.receive()? {
                    return Ok(Some(sample));
                }
            }
        }
        let deadline = Instant::now() + Duration::from_millis(timeout_ms);
        loop {
            let remaining = deadline.saturating_duration_since(Instant::now());
            if remaining.is_zero() {
                return Ok(None);
            }
            if self.wait(remaining)? {
                return Ok(None);
            }
            if let Some(sample) = self.receive()? {
                return Ok(Some(sample));
            }
            if Instant::now() >= deadline {
                return Ok(None);
            }
        }
    }

    /// Waits for one event notification; returns `true` when a signal interrupted the wait.
    fn wait(&self, timeout: Duration) -> Result<bool> {
        let result = if timeout == Duration::MAX {
            self.listener.blocking_wait(|_| {})
        } else {
            self.listener.timed_wait(|_| {}, timeout)
        };
        match result {
            Ok(_) => Ok(false),
            // SIGINT/SIGTERM wakes the listener; surface it as a spurious wakeup so callers
            // can observe their own stop flag instead of failing with an IPC error.
            Err(iceoryx2::port::listener::ListenerWaitError::InterruptSignal) => Ok(true),
            Err(error) => Err(Error::Ipc(error.to_string())),
        }
    }

    /// Type details of the subscribed topic.
    pub fn details(&self) -> TypeDetails {
        self.details
    }
}

/// One received sample; the bytes are borrowed from shared memory.
pub struct RawSample {
    sample: Sample<ipc::Service, [CustomPayloadMarker], ()>,
    dynamic: bool,
}

impl RawSample {
    /// Raw ABI bytes (`MsgHeader | metadata | payload` for dynamic topics).
    pub fn bytes(&self) -> &[u8] {
        let payload: &[CustomPayloadMarker] = &self.sample;
        // SAFETY: `CustomPayloadMarker` is a one-byte `#[repr(C)]` marker, so the slice is
        // exactly the shared-memory byte range and lives as long as `self`.
        unsafe { slice::from_raw_parts(payload.as_ptr().cast::<u8>(), payload.len()) }
    }

    /// Reads the 64-byte Talos header.
    pub fn header(&self) -> Option<MsgHeader> {
        let bytes = self.bytes();
        if bytes.len() < MSG_HEADER_SIZE {
            return None;
        }
        // SAFETY: length checked; `read_unaligned` accepts any alignment.
        Some(unsafe { core::ptr::read_unaligned(bytes.as_ptr().cast::<MsgHeader>()) })
    }

    /// Payload region without the 64/128-byte Talos prefix.
    pub fn payload(&self) -> &[u8] {
        let bytes = self.bytes();
        if self.dynamic {
            if bytes.len() <= DYNAMIC_PAYLOAD_OFFSET {
                return &[];
            }
            &bytes[DYNAMIC_PAYLOAD_OFFSET..]
        } else if bytes.len() <= MSG_HEADER_SIZE {
            &[]
        } else {
            &bytes[MSG_HEADER_SIZE..]
        }
    }

    /// Read-only 64-byte metadata block at offset 64 of a dynamic sample.
    ///
    /// Fixed-size (track A) messages carry their fields right after [`MsgHeader`] instead of
    /// a metadata block, so they return `None`.
    pub fn meta(&self) -> Option<&[u8]> {
        if !self.dynamic {
            return None;
        }
        let bytes = self.bytes();
        if bytes.len() < DYNAMIC_PAYLOAD_OFFSET {
            return None;
        }
        Some(&bytes[MSG_HEADER_SIZE..DYNAMIC_PAYLOAD_OFFSET])
    }

    /// Returns true when the topic uses the dynamic `[u8]` layout.
    pub fn is_dynamic(&self) -> bool {
        self.dynamic
    }
}

impl fmt::Debug for RawSample {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        formatter
            .debug_struct("RawSample")
            .field("len", &self.bytes().len())
            .field("dynamic", &self.dynamic)
            .finish()
    }
}

/// Type-agnostic publisher that loans raw shared-memory bytes.
pub struct BytePublisher {
    inner: Box<Publisher<ipc::Service, [CustomPayloadMarker], CustomHeaderMarker>>,
    details: TypeDetails,
    notifier: iceoryx2::port::notifier::Notifier<ipc::Service>,
    node_id: u32,
    type_hash: u64,
    max_payload: usize,
    seq: core::cell::Cell<u64>,
}

impl BytePublisher {
    /// Opens an existing dynamic topic or creates it with the given Talos attributes.
    ///
    /// Only dynamic (`[u8]`) topics are supported for publishing; fixed-size topics must
    /// be produced through [`crate::transport::Publisher`].
    pub fn open_or_create(
        node: &iceoryx2::node::Node<ipc::Service>,
        topic: &str,
        type_name: &str,
        type_hash: u64,
        qos: Qos,
        payload_alignment: usize,
        node_id: u32,
    ) -> Result<Self> {
        let details = match find_type_details(node, topic)? {
            Some(details) => {
                if !details.is_dynamic() {
                    return Err(Error::Ipc(format!(
                        "topic {topic:?} is fixed-size and cannot be loaned as bytes"
                    )));
                }
                details
            }
            None => TypeDetails::dynamic(payload_alignment)?,
        };
        let name = ServiceName::new(topic).map_err(|_| Error::InvalidName(topic.to_owned()))?;
        let (payload, user_header) = details.rebuild()?;
        let alignment = Alignment::new(details.payload_alignment()).unwrap_or(Alignment::ALIGN_64);
        // SAFETY: `details` was read from the registry of this exact topic, so the rebuilt
        // payload/user-header types and alignment match the publisher; skipping the
        // type-definition verification is the documented iceoryx2 escape hatch.
        let service = unsafe {
            node.service_builder(&name)
                .publish_subscribe::<[CustomPayloadMarker]>()
                .user_header::<CustomHeaderMarker>()
                .payload_alignment(alignment)
                .history_size(qos_history_size(qos))
                .subscriber_max_buffer_size(qos_buffer_size(qos))
                .enable_safe_overflow(!matches!(qos, Qos::Command))
                .__internal_set_payload_type_details(&payload)
                .__internal_set_user_header_type_details(&user_header)
                .__internal_skip_type_definition_verification()
                .open_or_create_with_attributes(&talos_attributes(type_name, type_hash)?)
        }
        .map_err(|error| Error::Ipc(error.to_string()))?;
        let inner = service
            .publisher_builder()
            .initial_max_slice_len(4096)
            .allocation_strategy(AllocationStrategy::PowerOfTwo)
            .create()
            .map_err(|error| Error::Ipc(error.to_string()))?;
        let event = node
            .service_builder(&crate::transport::event_name(topic)?)
            .event()
            .open_or_create()
            .map_err(|error| Error::Ipc(error.to_string()))?;
        let notifier = event
            .notifier_builder()
            .create()
            .map_err(|error| Error::Ipc(error.to_string()))?;
        Ok(Self {
            inner: Box::new(inner),
            details,
            notifier,
            node_id,
            type_hash,
            max_payload: max_payload_bytes(),
            seq: core::cell::Cell::new(0),
        })
    }

    /// Loans `payload_len` writable payload bytes plus the 128-byte Talos prefix.
    ///
    /// The returned loan already carries the header fields except `timestamp_ns`; the
    /// timestamp is stamped by [`Self::commit`] after the caller finished writing.
    pub fn loan(&self, payload_len: usize) -> Result<ByteLoan<'_>> {
        if self.max_payload != 0 && payload_len > self.max_payload {
            return Err(Error::PayloadTooLarge(payload_len));
        }
        let total = DYNAMIC_PAYLOAD_OFFSET
            .checked_add(payload_len)
            .ok_or(Error::PayloadTooLarge(payload_len))?;
        // SAFETY: the publisher configured a dynamic payload, so `total` is the byte count
        // and not an element count.
        let sample = unsafe { self.inner.loan_custom_payload(total) }
            .map_err(|error| Error::Ipc(error.to_string()))?;
        let seq = self.seq.get();
        self.seq.set(seq.wrapping_add(1));
        let mut sample = sample;
        let base = sample.payload_mut().as_mut_ptr().cast::<u8>();
        let mut loan = ByteLoan {
            sample: Some(sample),
            base,
            total,
            _publisher: core::marker::PhantomData,
        };
        let header = loan.header_mut();
        *header = MsgHeader::new(self.type_hash, seq, 0);
        header.payload_len = payload_len as u32;
        header.pub_node_id = self.node_id;
        Ok(loan)
    }

    /// Publishes a previously loaned sample, stamping the commit timestamp.
    pub fn commit(&self, loan: ByteLoan<'_>) -> Result<()> {
        self.commit_at(loan, monotonic_ns())
    }

    /// Publishes a previously loaned sample with an explicit timestamp.
    pub fn commit_at(&self, mut loan: ByteLoan<'_>, timestamp_ns: u64) -> Result<()> {
        loan.set_timestamp(timestamp_ns);
        loan.send()?;
        self.notifier
            .notify()
            .map(|_| ())
            .map_err(|error| Error::Ipc(error.to_string()))
    }

    /// Type details of the published topic.
    pub fn details(&self) -> TypeDetails {
        self.details
    }

    /// Type hash stamped into every header.
    pub fn type_hash(&self) -> u64 {
        self.type_hash
    }
}

fn qos_history_size(qos: Qos) -> usize {
    match qos {
        Qos::Sensor => 1,
        Qos::State => 1,
        Qos::Command => 8,
    }
}

fn qos_buffer_size(qos: Qos) -> usize {
    match qos {
        Qos::Sensor => 1,
        Qos::State => 1,
        Qos::Command => 16,
    }
}

fn qos_history_request(qos: Qos) -> usize {
    match qos {
        Qos::State => 1,
        _ => 0,
    }
}

/// A loaned shared-memory chunk: `MsgHeader | metadata | payload`.
pub struct ByteLoan<'a> {
    sample: Option<
        SampleMutUninit<ipc::Service, [MaybeUninit<CustomPayloadMarker>], CustomHeaderMarker>,
    >,
    base: *mut u8,
    total: usize,
    _publisher: core::marker::PhantomData<&'a BytePublisher>,
}

impl ByteLoan<'_> {
    /// Full chunk including the Talos prefix, read-only.
    pub fn bytes(&self) -> &[u8] {
        // SAFETY: the chunk is owned by this loan and `base` remains valid until the loan
        // is committed or dropped.
        unsafe { slice::from_raw_parts(self.base, self.total) }
    }

    /// Full writable chunk including the Talos prefix.
    pub fn bytes_mut(&mut self) -> &mut [u8] {
        // SAFETY: the loan grants exclusive access to its chunk.
        unsafe { slice::from_raw_parts_mut(self.base, self.total) }
    }

    /// Writable 64-byte metadata block at offset 64.
    pub fn meta_mut(&mut self) -> &mut [u8] {
        &mut self.bytes_mut()[MSG_HEADER_SIZE..DYNAMIC_PAYLOAD_OFFSET]
    }

    /// Writable payload at offset 128.
    pub fn payload_mut(&mut self) -> &mut [u8] {
        &mut self.bytes_mut()[DYNAMIC_PAYLOAD_OFFSET..]
    }

    /// Payload length in bytes.
    pub fn payload_len(&self) -> usize {
        self.total - DYNAMIC_PAYLOAD_OFFSET
    }

    fn header_mut(&mut self) -> &mut MsgHeader {
        // SAFETY: the chunk is 64-byte aligned shared memory and at least 128 bytes long;
        // `MsgHeader` has no invalid bit patterns.
        unsafe { &mut *self.base.cast::<MsgHeader>() }
    }

    fn set_timestamp(&mut self, timestamp_ns: u64) {
        self.header_mut().timestamp_ns = timestamp_ns;
    }

    fn send(mut self) -> Result<()> {
        let sample = self
            .sample
            .take()
            .ok_or_else(|| Error::Ipc("byte loan already consumed".to_owned()))?;
        // SAFETY: the loan was obtained from `loan_custom_payload`; every byte of the chunk
        // is a valid `CustomPayloadMarker`. `assume_init` is the only way to publish it.
        unsafe {
            sample
                .assume_init()
                .send()
                .map(|_| ())
                .map_err(|error| Error::Ipc(error.to_string()))
        }
    }
}

/// Sanity check used by tests and the FFI layer: a Talos header is always 64 bytes.
pub const fn header_size() -> usize {
    size_of::<MsgHeader>()
}

/// Per-message shared-memory cap derived from `TALOS_MAX_SHM_MB` (`0` means unlimited).
///
/// iceoryx2 0.10 has no data-segment size knob, so the deployment budget configured in
/// `profile.toml` `[resources]` is enforced as an upper bound on a single loan instead.
fn max_payload_bytes() -> usize {
    match std::env::var("TALOS_MAX_SHM_MB") {
        Ok(text) => text
            .trim()
            .parse::<u64>()
            .map(|mb| (mb as usize).saturating_mul(1024 * 1024))
            .unwrap_or(0),
        Err(_) => 0,
    }
}

/// Type-agnostic publisher over a fixed-size (track A) topic.
///
/// One loan is exactly `payload_size` bytes (`MsgHeader` + fields), byte-for-byte identical
/// to the chunk produced by [`crate::transport::Publisher<T>`]; no metadata block exists.
pub struct FixedPublisher {
    inner: Box<Publisher<ipc::Service, [CustomPayloadMarker], CustomHeaderMarker>>,
    notifier: iceoryx2::port::notifier::Notifier<ipc::Service>,
    node_id: u32,
    type_hash: u64,
    payload_size: usize,
    seq: core::cell::Cell<u64>,
}

impl FixedPublisher {
    /// Opens an existing fixed-size topic or creates it with the given Talos attributes.
    pub fn open_or_create(
        node: &iceoryx2::node::Node<ipc::Service>,
        topic: &str,
        type_name: &str,
        type_hash: u64,
        qos: Qos,
        payload_size: usize,
        node_id: u32,
    ) -> Result<Self> {
        if payload_size < MSG_HEADER_SIZE || !payload_size.is_multiple_of(MSG_HEADER_SIZE) {
            return Err(Error::Misaligned(payload_size));
        }
        let max_payload = max_payload_bytes();
        if max_payload != 0 && payload_size > max_payload {
            return Err(Error::PayloadTooLarge(payload_size));
        }
        let details = match find_type_details(node, topic)? {
            Some(details) => {
                if details.is_dynamic() {
                    return Err(Error::Ipc(format!(
                        "topic {topic:?} is dynamic and cannot be published as a fixed message"
                    )));
                }
                if details.payload_size() != payload_size {
                    return Err(Error::Ipc(format!(
                        "topic {topic:?} carries {} bytes but the publisher declares {payload_size}",
                        details.payload_size()
                    )));
                }
                details
            }
            None => TypeDetails::fixed(type_name, payload_size, MSG_HEADER_SIZE)?,
        };
        let name = ServiceName::new(topic).map_err(|_| Error::InvalidName(topic.to_owned()))?;
        let (payload, user_header) = details.rebuild()?;
        let alignment = Alignment::new(details.payload_alignment()).unwrap_or(Alignment::ALIGN_64);
        // SAFETY: `details` was read from the registry of this exact topic (or built from the
        // caller's stable type name), so payload type details and alignment are exact;
        // skipping the type-definition verification is the documented escape hatch.
        let service = unsafe {
            node.service_builder(&name)
                .publish_subscribe::<[CustomPayloadMarker]>()
                .user_header::<CustomHeaderMarker>()
                .payload_alignment(alignment)
                .history_size(qos_history_size(qos))
                .subscriber_max_buffer_size(qos_buffer_size(qos))
                .enable_safe_overflow(!matches!(qos, Qos::Command))
                .__internal_set_payload_type_details(&payload)
                .__internal_set_user_header_type_details(&user_header)
                .__internal_skip_type_definition_verification()
                .open_or_create_with_attributes(&talos_attributes(type_name, type_hash)?)
        }
        .map_err(|error| Error::Ipc(error.to_string()))?;
        let inner = service
            .publisher_builder()
            .allocation_strategy(AllocationStrategy::Static)
            .create()
            .map_err(|error| Error::Ipc(error.to_string()))?;
        let event = node
            .service_builder(&crate::transport::event_name(topic)?)
            .event()
            .open_or_create()
            .map_err(|error| Error::Ipc(error.to_string()))?;
        let notifier = event
            .notifier_builder()
            .create()
            .map_err(|error| Error::Ipc(error.to_string()))?;
        Ok(Self {
            inner: Box::new(inner),
            notifier,
            node_id,
            type_hash,
            payload_size,
            seq: core::cell::Cell::new(0),
        })
    }

    /// Loans the whole fixed-size message; the caller writes every byte.
    ///
    /// The header is pre-stamped with a fresh sequence number, the type hash and the node
    /// id, but `timestamp_ns` stays zero until [`Self::commit`].
    pub fn loan(&self) -> Result<FixedLoan<'_>> {
        // SAFETY: fixed-payload services loan exactly one element (`payload_size` bytes).
        let mut sample = unsafe { self.inner.loan_custom_payload(1) }
            .map_err(|error| Error::Ipc(error.to_string()))?;
        let base = sample.payload_mut().as_mut_ptr().cast::<u8>();
        let seq = self.seq.get();
        self.seq.set(seq.wrapping_add(1));
        let mut loan = FixedLoan {
            sample: Some(sample),
            base,
            size: self.payload_size,
            seq,
            _publisher: core::marker::PhantomData,
        };
        let size = self.payload_size;
        let header = loan.header_mut();
        *header = MsgHeader::new(self.type_hash, seq, 0);
        header.payload_len = (size - MSG_HEADER_SIZE) as u32;
        header.pub_node_id = self.node_id;
        Ok(loan)
    }

    /// Publishes a previously loaned fixed-size sample, stamping the commit timestamp.
    pub fn commit(&self, loan: FixedLoan<'_>) -> Result<()> {
        self.commit_at(loan, monotonic_ns())
    }

    /// Publishes a previously loaned fixed-size sample with an explicit timestamp.
    pub fn commit_at(&self, mut loan: FixedLoan<'_>, timestamp_ns: u64) -> Result<()> {
        // A caller that initialized the whole struct with `T{}` also reset the header, so
        // every header field is re-stamped here instead of trusting the loan.
        let size = self.payload_size;
        let seq = loan.seq;
        let header = loan.header_mut();
        *header = MsgHeader::new(self.type_hash, seq, timestamp_ns);
        header.payload_len = (size - MSG_HEADER_SIZE) as u32;
        header.pub_node_id = self.node_id;
        loan.send()?;
        self.notifier
            .notify()
            .map(|_| ())
            .map_err(|error| Error::Ipc(error.to_string()))
    }

    /// Size in bytes of one fixed-size message.
    pub fn payload_size(&self) -> usize {
        self.payload_size
    }
}

/// A loaned fixed-size chunk: the complete `T` including its [`MsgHeader`].
pub struct FixedLoan<'a> {
    sample: Option<
        SampleMutUninit<ipc::Service, [MaybeUninit<CustomPayloadMarker>], CustomHeaderMarker>,
    >,
    base: *mut u8,
    size: usize,
    seq: u64,
    _publisher: core::marker::PhantomData<&'a FixedPublisher>,
}

impl FixedLoan<'_> {
    /// Full message bytes, read-only.
    pub fn bytes(&self) -> &[u8] {
        // SAFETY: the chunk is owned by this loan and `base` remains valid until the loan is
        // committed or dropped.
        unsafe { slice::from_raw_parts(self.base, self.size) }
    }

    /// Full message bytes, writable.
    pub fn bytes_mut(&mut self) -> &mut [u8] {
        // SAFETY: the loan grants exclusive access to its chunk.
        unsafe { slice::from_raw_parts_mut(self.base, self.size) }
    }

    /// Size in bytes of the whole message.
    pub fn len(&self) -> usize {
        self.size
    }

    /// Returns true when the loan carries no bytes (never the case for valid loans).
    pub fn is_empty(&self) -> bool {
        self.size == 0
    }

    fn header_mut(&mut self) -> &mut MsgHeader {
        // SAFETY: the chunk is 64-byte aligned shared memory and at least 64 bytes long;
        // `MsgHeader` has no invalid bit patterns.
        unsafe { &mut *self.base.cast::<MsgHeader>() }
    }

    fn send(mut self) -> Result<()> {
        let sample = self
            .sample
            .take()
            .ok_or_else(|| Error::Ipc("fixed loan already consumed".to_owned()))?;
        // SAFETY: the loan was obtained from `loan_custom_payload(1)`; every byte of the chunk
        // is a valid `CustomPayloadMarker`.
        unsafe {
            sample
                .assume_init()
                .send()
                .map(|_| ())
                .map_err(|error| Error::Ipc(error.to_string()))
        }
    }
}

/// Returns the magic expected in a valid [`MsgHeader`].
pub const fn magic() -> u32 {
    MSG_MAGIC
}
