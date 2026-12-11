//! Track-A binary contract: FFI-style raw fixed ports and typed Rust ports must exchange the
//! exact same bytes on the same topic, in both directions.

use std::time::{Duration, Instant};

use talos_abi::{type_hash, FixedMsg, MsgHeader, TypeHash};
use talos_core::context::Context;
use talos_core::raw::{ByteSubscriber, FixedPublisher};
use talos_core::transport::{Publisher, Subscriber};
use talos_core::Qos;

const MESSAGE_SIZE: usize = 128;

#[repr(C, align(64))]
#[derive(Clone, Copy, Debug)]
struct TestFixed {
    header: MsgHeader,
    value: u64,
    reserved: [u8; 56],
}

impl TestFixed {
    fn new(value: u64) -> Self {
        Self {
            header: MsgHeader::default(),
            value,
            reserved: [0; 56],
        }
    }
}

impl TypeHash for TestFixed {
    const TYPE_NAME: &'static str = "test.FixedInterop";
    const TYPE_HASH: u64 = type_hash("test.FixedInterop");
}

impl FixedMsg for TestFixed {
    fn header(&self) -> &MsgHeader {
        &self.header
    }

    fn header_mut(&mut self) -> &mut MsgHeader {
        &mut self.header
    }
}

#[test]
fn raw_fixed_publisher_feeds_typed_subscriber() {
    let context = Context::create("interop-raw-to-typed").expect("context");
    let publisher = FixedPublisher::open_or_create(
        context.node(),
        "/interop/raw_to_typed",
        TestFixed::TYPE_NAME,
        TestFixed::TYPE_HASH,
        Qos::Sensor,
        MESSAGE_SIZE,
        context.node_id(),
    )
    .expect("raw publisher");
    let subscriber =
        Subscriber::<TestFixed>::create(context.node(), "/interop/raw_to_typed", Qos::Sensor)
            .expect("typed subscriber");

    let mut loan = publisher.loan().expect("loan");
    {
        let bytes = loan.bytes_mut();
        bytes.fill(0);
        // The caller owns the whole message body; the header is re-stamped on commit.
        bytes[64..72].copy_from_slice(&0x2A_u64.to_ne_bytes());
    }
    publisher.commit(loan).expect("commit");

    let deadline = Instant::now() + Duration::from_secs(2);
    loop {
        if let Some(sample) = subscriber.receive().expect("receive") {
            assert_eq!(sample.0.value, 0x2A);
            assert_eq!(sample.0.header.payload_len, (MESSAGE_SIZE - 64) as u32);
            assert_eq!(sample.0.header.type_hash, TestFixed::TYPE_HASH);
            return;
        }
        assert!(Instant::now() < deadline, "typed subscriber saw no sample");
        std::thread::sleep(Duration::from_millis(2));
    }
}

#[test]
fn typed_publisher_feeds_raw_fixed_subscriber() {
    let context = Context::create("interop-typed-to-raw").expect("context");
    let mut publisher = Publisher::<TestFixed>::create(
        context.node(),
        "/interop/typed_to_raw",
        Qos::Sensor,
        context.node_id(),
    )
    .expect("typed publisher");
    let subscriber = ByteSubscriber::open(context.node(), "/interop/typed_to_raw", Qos::Sensor)
        .expect("raw subscriber");

    let mut message = TestFixed::new(0x51);
    message.header = MsgHeader::new(TestFixed::TYPE_HASH, 0, 0);
    publisher.send(&message).expect("send");

    let deadline = Instant::now() + Duration::from_secs(2);
    loop {
        if let Some(sample) = subscriber.take_timeout(0).expect("receive") {
            assert!(!sample.is_dynamic());
            assert_eq!(sample.bytes().len(), MESSAGE_SIZE);
            assert!(sample.meta().is_none());
            let header = sample.header().expect("header");
            assert_eq!(header.payload_len, (MESSAGE_SIZE - 64) as u32);
            assert_eq!(header.type_hash, TestFixed::TYPE_HASH);
            return;
        }
        assert!(Instant::now() < deadline, "raw subscriber saw no sample");
        std::thread::sleep(Duration::from_millis(2));
    }
}

#[test]
fn event_driven_take_times_out_without_polling_delay() {
    let context = Context::create("interop-timeout").expect("context");
    let publisher = FixedPublisher::open_or_create(
        context.node(),
        "/interop/timeout",
        TestFixed::TYPE_NAME,
        TestFixed::TYPE_HASH,
        Qos::Sensor,
        MESSAGE_SIZE,
        context.node_id(),
    )
    .expect("raw publisher");
    let subscriber =
        ByteSubscriber::open(context.node(), "/interop/timeout", Qos::Sensor).expect("subscriber");

    let started = Instant::now();
    assert!(subscriber.take_timeout(40).expect("take").is_none());
    let waited = started.elapsed();
    assert!(
        waited >= Duration::from_millis(35) && waited < Duration::from_millis(500),
        "unexpected wait {waited:?}"
    );

    let mut loan = publisher.loan().expect("loan");
    loan.bytes_mut().fill(0);
    publisher.commit(loan).expect("commit");
    assert!(subscriber.take_timeout(500).expect("take").is_some());
}
