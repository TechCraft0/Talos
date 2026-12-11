//! Type-agnostic service introspection and raw sample access.
//!
//! Talos diagnostics never link `talos-msgs`. Instead they read the iceoryx2
//! service registry, which carries the exact payload/user-header type details of
//! every live topic, and open the service through the gateway markers
//! (`CustomPayloadMarker` / `CustomHeaderMarker`) with those details injected.
//!
//! Both fixed-size Talos messages (`Wire<T>`, payload variant `FixedSize`) and
//! dynamic slices (`[u8]`, payload variant `Dynamic`) are therefore readable and
//! writable without any schema.

use core::fmt;
use core::mem::size_of;
use core::slice;

use anyhow::{anyhow, bail, Context, Result};
use iceoryx2::port::subscriber::Subscriber;
use iceoryx2::prelude::*;
use iceoryx2::service::attribute::{AttributeKey, AttributeSet, AttributeValue, AttributeVerifier};
use iceoryx2::service::ipc;
use iceoryx2::service::marker::{CustomHeaderMarker, CustomPayloadMarker};
use iceoryx2::service::port_factory::publish_subscribe::PortFactory;
use iceoryx2::service::port_factory::PortFactory as _;
use iceoryx2::service::static_config::message_type_details::{
    MessageTypeDetails, TypeDetail, TypeVariant,
};

/// Service attribute carrying the stable Talos type name.
pub const ATTR_TYPE_NAME: &str = "talos.type_name";
/// Service attribute carrying the stable Talos type hash (`#018x` formatted).
pub const ATTR_TYPE_HASH: &str = "talos.type_hash";

const META_PAYLOAD_VARIANT: &str = "talos.payload.variant";
const META_PAYLOAD_TYPE: &str = "talos.payload.type";
const META_PAYLOAD_SIZE: &str = "talos.payload.size";
const META_PAYLOAD_ALIGN: &str = "talos.payload.align";
const META_USER_VARIANT: &str = "talos.user.variant";
const META_USER_TYPE: &str = "talos.user.type";
const META_USER_SIZE: &str = "talos.user.size";
const META_USER_ALIGN: &str = "talos.user.align";

/// Snapshot of the two ABI type blocks that describe one topic.
#[derive(Debug, Clone, Copy)]
pub struct TypeDetailsRecord {
    /// Payload block (`Wire<T>` for fixed messages, `[u8]` for dynamic ones).
    pub payload: TypeDetail,
    /// iceoryx2 user header block (normally empty for Talos topics).
    pub user_header: TypeDetail,
}

impl TypeDetailsRecord {
    /// Captures the details from an iceoryx2 static configuration.
    pub fn from_message_type_details(details: &MessageTypeDetails) -> Self {
        Self {
            payload: details.payload,
            user_header: details.user_header,
        }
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

    /// Payload type name (display form).
    pub fn payload_type_name(&self) -> String {
        format!("{}", self.payload.type_name())
    }

    /// Encodes the details into MCAP channel metadata.
    pub fn to_metadata(&self) -> std::collections::BTreeMap<String, String> {
        let mut map = std::collections::BTreeMap::new();
        insert_detail(
            &mut map,
            &self.payload,
            META_PAYLOAD_VARIANT,
            META_PAYLOAD_TYPE,
            META_PAYLOAD_SIZE,
            META_PAYLOAD_ALIGN,
        );
        insert_detail(
            &mut map,
            &self.user_header,
            META_USER_VARIANT,
            META_USER_TYPE,
            META_USER_SIZE,
            META_USER_ALIGN,
        );
        map
    }

    /// Decodes details previously written by [`Self::to_metadata`].
    pub fn from_metadata(metadata: &std::collections::BTreeMap<String, String>) -> Result<Self> {
        Ok(Self {
            payload: read_detail(
                metadata,
                "payload",
                META_PAYLOAD_VARIANT,
                META_PAYLOAD_TYPE,
                META_PAYLOAD_SIZE,
                META_PAYLOAD_ALIGN,
            )?,
            user_header: read_detail(
                metadata,
                "user",
                META_USER_VARIANT,
                META_USER_TYPE,
                META_USER_SIZE,
                META_USER_ALIGN,
            )?,
        })
    }

    fn payload_override(&self) -> Result<TypeDetail> {
        rebuild_detail(&self.payload)
    }

    fn user_header_override(&self) -> Result<TypeDetail> {
        rebuild_detail(&self.user_header)
    }
}

fn insert_detail(
    map: &mut std::collections::BTreeMap<String, String>,
    detail: &TypeDetail,
    variant_key: &str,
    type_key: &str,
    size_key: &str,
    align_key: &str,
) {
    let variant = match detail.variant() {
        TypeVariant::FixedSize => "fixed",
        TypeVariant::Dynamic => "dynamic",
    };
    map.insert(variant_key.to_owned(), variant.to_owned());
    map.insert(type_key.to_owned(), format!("{}", detail.type_name()));
    map.insert(size_key.to_owned(), detail.size().to_string());
    map.insert(align_key.to_owned(), detail.alignment().to_string());
}

fn read_detail(
    metadata: &std::collections::BTreeMap<String, String>,
    prefix: &str,
    variant_key: &str,
    type_key: &str,
    size_key: &str,
    align_key: &str,
) -> Result<TypeDetail> {
    let variant = match metadata
        .get(variant_key)
        .map(String::as_str)
        .ok_or_else(|| anyhow!("missing {prefix} variant metadata"))?
    {
        "fixed" => TypeVariant::FixedSize,
        "dynamic" => TypeVariant::Dynamic,
        other => bail!("unknown {prefix} variant {other:?}"),
    };
    let type_name = metadata
        .get(type_key)
        .ok_or_else(|| anyhow!("missing {prefix} type name metadata"))?;
    let size: usize = metadata
        .get(size_key)
        .ok_or_else(|| anyhow!("missing {prefix} size metadata"))?
        .parse()
        .with_context(|| format!("invalid {prefix} size metadata"))?;
    let alignment: usize = metadata
        .get(align_key)
        .ok_or_else(|| anyhow!("missing {prefix} alignment metadata"))?
        .parse()
        .with_context(|| format!("invalid {prefix} alignment metadata"))?;
    TypeDetail::__internal_new_from_parts(variant, type_name, size, alignment)
        .map_err(|error| anyhow!("invalid {prefix} type details: {error:?}"))
}

fn rebuild_detail(detail: &TypeDetail) -> Result<TypeDetail> {
    TypeDetail::__internal_new_from_parts(
        detail.variant(),
        &format!("{}", detail.type_name()),
        detail.size(),
        detail.alignment(),
    )
    .map_err(|error| anyhow!("invalid type details: {error:?}"))
}

/// One live publish-subscribe topic as seen by the diagnostics layer.
#[derive(Debug, Clone)]
pub struct TopicInfo {
    /// Topic name.
    pub name: String,
    /// Talos type name from the `talos.type_name` attribute (fallback: payload type).
    pub type_name: String,
    /// Talos type hash from the `talos.type_hash` attribute.
    pub type_hash: Option<u64>,
    /// Payload/user-header type details.
    pub details: TypeDetailsRecord,
    /// Number of publishers currently attached.
    pub publishers: usize,
    /// Number of subscribers currently attached.
    pub subscribers: usize,
    /// Largest subscriber queue the topic's publishers accept.
    pub subscriber_max_buffer_size: usize,
}

impl TopicInfo {
    /// Compact payload specification for `talos list`.
    pub fn payload_spec(&self) -> String {
        let variant = match self.details.payload_variant() {
            TypeVariant::FixedSize => "fixed",
            TypeVariant::Dynamic => "dyn",
        };
        format!(
            "{variant}:{}B/{}B",
            self.details.payload_size(),
            self.details.payload_alignment()
        )
    }
}

/// Creates a short-lived diagnostic iceoryx2 node.
pub fn create_node(prefix: &str) -> Result<iceoryx2::node::Node<ipc::Service>> {
    let name = format!("{prefix}-{}", std::process::id());
    let node_name = NodeName::new(&name).map_err(|_| anyhow!("invalid node name {name:?}"))?;
    NodeBuilder::new()
        .name(&node_name)
        .create::<ipc::Service>()
        .map_err(|error| anyhow!("unable to create iceoryx2 node: {error:?}"))
}

fn attribute_value(attributes: &AttributeSet, key: &str) -> Option<String> {
    let key = AttributeKey::new(key.as_bytes()).ok()?;
    attributes
        .key_value(&key, 0)
        .map(|value| format!("{value}"))
}

/// Scans the iceoryx2 registry for every live publish-subscribe topic.
pub fn scan_topics(node: &iceoryx2::node::Node<ipc::Service>) -> Result<Vec<TopicInfo>> {
    struct Raw {
        name: String,
        details: TypeDetailsRecord,
        type_name: String,
        type_hash: Option<u64>,
        subscriber_max_buffer_size: usize,
    }

    let mut raw = Vec::new();
    ipc::Service::list(Config::global_config(), |details| {
        if !matches!(
            details.static_details.messaging_pattern(),
            iceoryx2::service::static_config::messaging_pattern::MessagingPattern::PublishSubscribe(
                _
            )
        ) {
            return CallbackProgression::Continue;
        }
        let static_config = details.static_details.publish_subscribe();
        let type_details =
            TypeDetailsRecord::from_message_type_details(static_config.message_type_details());
        let attributes = details.static_details.attributes();
        let attr_name = attribute_value(attributes, ATTR_TYPE_NAME);
        let attr_hash = attribute_value(attributes, ATTR_TYPE_HASH)
            .and_then(|text| u64::from_str_radix(text.trim_start_matches("0x"), 16).ok());
        raw.push(Raw {
            name: format!("{}", details.static_details.name()),
            details: type_details,
            type_name: attr_name.unwrap_or_else(|| type_details.payload_type_name()),
            type_hash: attr_hash,
            subscriber_max_buffer_size: static_config.subscriber_max_buffer_size(),
        });
        CallbackProgression::Continue
    })
    .map_err(|error| anyhow!("unable to list iceoryx2 services: {error:?}"))?;

    let mut topics = Vec::with_capacity(raw.len());
    for entry in raw {
        let (publishers, subscribers) =
            service_port_counts(node, &entry.name, &entry.details).unwrap_or_default();
        topics.push(TopicInfo {
            name: entry.name,
            type_name: entry.type_name,
            type_hash: entry.type_hash,
            details: entry.details,
            publishers,
            subscribers,
            subscriber_max_buffer_size: entry.subscriber_max_buffer_size,
        });
    }
    topics.sort_by(|left, right| left.name.cmp(&right.name));
    Ok(topics)
}

/// Returns the number of publisher and subscriber ports of a topic.
pub fn service_port_counts(
    node: &iceoryx2::node::Node<ipc::Service>,
    topic: &str,
    details: &TypeDetailsRecord,
) -> Result<(usize, usize)> {
    let service_name = ServiceName::new(topic).map_err(|_| anyhow!("invalid topic {topic:?}"))?;
    let service = open_raw_service(node, &service_name, details, false)?;
    let mut publishers = 0;
    let mut subscribers = 0;
    service.dynamic_config().list_publishers(|_| {
        publishers += 1;
        CallbackProgression::Continue
    });
    service.dynamic_config().list_subscribers(|_| {
        subscribers += 1;
        CallbackProgression::Continue
    });
    Ok((publishers, subscribers))
}

fn open_raw_service(
    node: &iceoryx2::node::Node<ipc::Service>,
    name: &ServiceName,
    details: &TypeDetailsRecord,
    gateway_writer: bool,
) -> Result<PortFactory<ipc::Service, [CustomPayloadMarker], CustomHeaderMarker>> {
    let payload = details.payload_override()?;
    let user_header = details.user_header_override()?;
    let alignment = Alignment::new(details.payload_alignment()).unwrap_or(Alignment::ALIGN_1);

    // SAFETY: `details` was read from the registry of this exact topic, so the payload and
    // user-header layouts plus the alignment match the publisher; skipping the type
    // definition verification is the documented iceoryx2 escape hatch used by Talos.
    let builder = unsafe {
        node.service_builder(name)
            .publish_subscribe::<[CustomPayloadMarker]>()
            .user_header::<CustomHeaderMarker>()
            .payload_alignment(alignment)
            .__internal_set_payload_type_details(&payload)
            .__internal_set_user_header_type_details(&user_header)
            .__internal_skip_type_definition_verification()
    };

    if gateway_writer {
        builder
            .open_or_create()
            .map_err(|error| anyhow!("unable to open topic {:?}: {error:?}", format!("{name}")))
    } else {
        builder
            .open()
            .map_err(|error| anyhow!("unable to open topic {:?}: {error:?}", format!("{name}")))
    }
}

/// Type-agnostic subscriber that yields raw ABI bytes.
pub struct RawSubscriber {
    inner: Subscriber<ipc::Service, [CustomPayloadMarker], ()>,
}

impl RawSubscriber {
    /// Opens an existing topic with latest-sample-wins semantics.
    pub fn open_sensor(
        node: &iceoryx2::node::Node<ipc::Service>,
        topic: &str,
        details: &TypeDetailsRecord,
    ) -> Result<Self> {
        Self::open_with_buffer(node, topic, details, 1)
    }

    /// Opens an existing topic with an explicit subscriber queue depth.
    ///
    /// The depth is capped by the topic's `subscriber_max_buffer_size`; recording uses this so
    /// a short scheduler stall cannot silently drop samples.
    pub fn open_with_buffer(
        node: &iceoryx2::node::Node<ipc::Service>,
        topic: &str,
        details: &TypeDetailsRecord,
        buffer_size: usize,
    ) -> Result<Self> {
        let name = ServiceName::new(topic).map_err(|_| anyhow!("invalid topic {topic:?}"))?;
        let payload = details.payload_override()?;
        let alignment = Alignment::new(details.payload_alignment()).unwrap_or(Alignment::ALIGN_1);
        // SAFETY: `details` comes from the registry of this exact topic, so the rebuilt
        // payload layout and alignment match the publisher; verification is skipped on purpose.
        let service = unsafe {
            node.service_builder(&name)
                .publish_subscribe::<[CustomPayloadMarker]>()
                .payload_alignment(alignment)
                .__internal_set_payload_type_details(&payload)
                .__internal_skip_type_definition_verification()
                .open()
        }
        .map_err(|error| anyhow!("unable to open topic {topic:?}: {error:?}"))?;
        let subscriber = service
            .subscriber_builder()
            .buffer_size(buffer_size.max(1))
            .history_request(0)
            .create()
            .map_err(|error| anyhow!("unable to subscribe to {topic:?}: {error:?}"))?;
        Ok(Self { inner: subscriber })
    }

    /// Receives the next raw sample, if any.
    pub fn receive(&self) -> Result<Option<RawSample>> {
        self.inner
            .receive()
            .map_err(|error| anyhow!("receive failed: {error:?}"))
    }
}

/// Raw sample returned by [`RawSubscriber`].
pub type RawSample = iceoryx2::sample::Sample<ipc::Service, [CustomPayloadMarker], ()>;

/// Views a raw sample as bytes.
pub fn sample_bytes(sample: &RawSample) -> &[u8] {
    let payload: &[CustomPayloadMarker] = sample;
    // SAFETY: `CustomPayloadMarker` is a one-byte `#[repr(C)]` marker, so the slice is
    // exactly the payload byte range owned by iceoryx2 for the lifetime of `sample`.
    unsafe { slice::from_raw_parts(payload.as_ptr().cast::<u8>(), payload.len()) }
}

/// Type-agnostic publisher used by `talos play`.
pub struct RawPublisher {
    inner: iceoryx2::port::publisher::Publisher<
        ipc::Service,
        [CustomPayloadMarker],
        CustomHeaderMarker,
    >,
    details: TypeDetailsRecord,
}

/// Subscriber queue depth requested when a replay topic is created.
pub const PLAY_SUBSCRIBER_CAPACITY: usize = 16;

fn open_publish_service(
    node: &iceoryx2::node::Node<ipc::Service>,
    name: &ServiceName,
    details: &TypeDetailsRecord,
    attributes: &AttributeVerifier,
    with_capacity: bool,
) -> Result<PortFactory<ipc::Service, [CustomPayloadMarker], CustomHeaderMarker>> {
    let payload = details.payload_override()?;
    let user_header = details.user_header_override()?;
    let alignment = Alignment::new(details.payload_alignment()).unwrap_or(Alignment::ALIGN_1);
    let mut builder = node
        .service_builder(name)
        .publish_subscribe::<[CustomPayloadMarker]>()
        .user_header::<CustomHeaderMarker>()
        .payload_alignment(alignment);
    if with_capacity {
        builder = builder.subscriber_max_buffer_size(PLAY_SUBSCRIBER_CAPACITY);
    }
    // SAFETY: `details` comes from the registry of this exact topic, so the rebuilt payload
    // and user-header layouts match the publisher; verification is skipped on purpose.
    unsafe {
        builder
            .__internal_set_payload_type_details(&payload)
            .__internal_set_user_header_type_details(&user_header)
            .__internal_skip_type_definition_verification()
            .open_or_create_with_attributes(attributes)
    }
    .map_err(|error| anyhow!("{error:?}"))
}

impl RawPublisher {
    /// Opens an existing topic or creates it with the recorded Talos attributes.
    #[allow(clippy::too_many_arguments)]
    pub fn open_or_create(
        node: &iceoryx2::node::Node<ipc::Service>,
        topic: &str,
        details: &TypeDetailsRecord,
        attr_type_name: Option<&str>,
        attr_type_hash: Option<u64>,
    ) -> Result<Self> {
        let name = ServiceName::new(topic).map_err(|_| anyhow!("invalid topic {topic:?}"))?;
        let attributes = match (attr_type_name, attr_type_hash) {
            (Some(type_name), Some(type_hash)) => talos_attributes(type_name, type_hash)?,
            _ => AttributeVerifier::new(),
        };

        // Prefer a queue-friendly topic; when replaying into a live topic whose publishers
        // allow a smaller queue, fall back to the existing capacity instead of failing.
        let service = open_publish_service(node, &name, details, &attributes, true)
            .or_else(|_| open_publish_service(node, &name, details, &attributes, false))
            .map_err(|error| anyhow!("unable to open topic {topic:?}: {error:?}"))?;

        let inner = service
            .publisher_builder()
            .initial_max_slice_len(1024)
            .allocation_strategy(AllocationStrategy::PowerOfTwo)
            .create()
            .map_err(|error| anyhow!("unable to publish on {topic:?}: {error:?}"))?;
        Ok(Self {
            inner,
            details: *details,
        })
    }

    /// Injects one raw ABI payload into shared memory.
    pub fn send_raw(&self, raw: &[u8]) -> Result<()> {
        let size = self.details.payload_size();
        let slice_len = match self.details.payload_variant() {
            TypeVariant::FixedSize => {
                if raw.len() != size {
                    bail!(
                        "fixed payload size mismatch: recorded {size} bytes, replaying {} bytes",
                        raw.len()
                    );
                }
                1
            }
            TypeVariant::Dynamic => {
                if size == 0 || !raw.len().is_multiple_of(size) {
                    bail!(
                        "dynamic replay length {} is not a multiple of {size}",
                        raw.len()
                    );
                }
                raw.len() / size
            }
        };

        // SAFETY: `slice_len` is derived from the replay payload byte length and the message
        // element size, and the topic was opened with the registry payload details, so the
        // loaned slice length matches the registered payload type.
        let sample = unsafe { self.inner.loan_custom_payload(slice_len) }
            .map_err(|error| anyhow!("loan failed: {error:?}"))?;
        let payload_len = sample.payload().len();
        if payload_len != raw.len() {
            bail!(
                "replay payload capacity mismatch: expected {} bytes, got {payload_len}",
                raw.len()
            );
        }
        let sample = sample.write_from_fn(|index| {
            // SAFETY: `CustomPayloadMarker` is a one-byte `#[repr(C)]` marker, so every byte
            // value is a valid marker value.
            unsafe { core::mem::transmute::<u8, CustomPayloadMarker>(raw[index]) }
        });
        sample
            .send()
            .map(|_| ())
            .map_err(|error| anyhow!("send failed: {error:?}"))
    }
}

fn talos_attributes(type_name: &str, type_hash: u64) -> Result<AttributeVerifier> {
    let name_key =
        AttributeKey::new(ATTR_TYPE_NAME.as_bytes()).map_err(|error| anyhow!("{error:?}"))?;
    let hash_key =
        AttributeKey::new(ATTR_TYPE_HASH.as_bytes()).map_err(|error| anyhow!("{error:?}"))?;
    let name_value =
        AttributeValue::new(type_name.as_bytes()).map_err(|error| anyhow!("{error:?}"))?;
    let hash_text = format!("{type_hash:#018x}");
    let hash_value =
        AttributeValue::new(hash_text.as_bytes()).map_err(|error| anyhow!("{error:?}"))?;
    AttributeVerifier::new()
        .require(&name_key, &name_value)
        .map_err(|error| anyhow!("{error:?}"))?
        .require(&hash_key, &hash_value)
        .map_err(|error| anyhow!("{error:?}"))
}

/// Reads the 64-byte Talos header from a raw sample.
pub fn read_header(raw: &[u8]) -> Option<talos_abi::MsgHeader> {
    if raw.len() < size_of::<talos_abi::MsgHeader>() {
        return None;
    }
    // SAFETY: length checked above; `read_unaligned` accepts any byte alignment.
    Some(unsafe { core::ptr::read_unaligned(raw.as_ptr().cast::<talos_abi::MsgHeader>()) })
}

/// Monotonic clock in nanoseconds.
pub fn monotonic_ns() -> u64 {
    let mut timespec = libc::timespec {
        tv_sec: 0,
        tv_nsec: 0,
    };
    // SAFETY: `timespec` is a valid out-pointer.
    unsafe {
        libc::clock_gettime(libc::CLOCK_MONOTONIC, &mut timespec);
    }
    (timespec.tv_sec as u64)
        .wrapping_mul(1_000_000_000)
        .wrapping_add(timespec.tv_nsec as u64)
}

impl fmt::Display for TypeDetailsRecord {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            formatter,
            "payload {} {}B/{}B",
            self.payload_type_name(),
            self.payload_size(),
            self.payload_alignment()
        )
    }
}
