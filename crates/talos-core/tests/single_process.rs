//! Single-process tests: timers, both zero-copy loan paths and the two QoS profiles.

use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use talos_core::{Node, Qos};
use talos_msgs::{ImuMsg, MsgHeader};

const PERIOD: Duration = Duration::from_millis(5);
const DEADLINE: Duration = Duration::from_secs(10);

type Received = Arc<Mutex<Vec<u64>>>;

fn header(seq: u64) -> MsgHeader {
    MsgHeader {
        seq,
        timestamp_ns: seq,
    }
}

fn imu(seq: u64) -> ImuMsg {
    ImuMsg {
        header: header(seq),
        accel: [1.0, 2.0, 3.0],
        gyro: [4.0, 5.0, 6.0],
        orientation: [0.0, 0.0, 0.0, 1.0],
    }
}

fn sink() -> (Received, impl FnMut(&ImuMsg) + 'static) {
    let received: Received = Arc::new(Mutex::new(Vec::new()));
    let clone = received.clone();
    let callback = move |msg: &ImuMsg| clone.lock().unwrap().push(msg.header.seq);
    (received, callback)
}

/// Runs `spin_once` until `done` holds or the deadline passes.
fn spin_until(node: &mut Node, done: impl Fn() -> bool) {
    let deadline = Instant::now() + DEADLINE;
    while !done() {
        assert!(Instant::now() < deadline, "timed out waiting for events");
        node.spin_once(Duration::from_millis(100))
            .expect("spin_once");
    }
}

#[test]
fn timer_drives_pub_sub_round_trip_through_both_loan_paths() {
    let (received, callback) = sink();
    let mut node = Node::new("single/round-trip").expect("node");
    let publisher = node
        .create_publisher::<ImuMsg>("/single/round_trip", Qos::Reliable)
        .expect("publisher");
    node.create_subscriber("/single/round_trip", Qos::Reliable, callback)
        .expect("subscriber");

    let seq = Mutex::new(0u64);
    node.create_timer(PERIOD, move || {
        let mut seq = seq.lock().unwrap();
        *seq += 1;
        let seq = *seq;
        let mut sample = publisher.loan_uninit().expect("loan");
        if seq.is_multiple_of(2) {
            sample.write_payload(imu(seq)).send().expect("send");
        } else {
            // SAFETY: the payload is fully initialized before `assume_init`.
            unsafe {
                sample.payload_mut().write(imu(seq));
                sample.assume_init().send().expect("send");
            }
        }
    })
    .expect("timer");

    let target = 40;
    spin_until(&mut node, || received.lock().unwrap().len() >= target);

    let got = received.lock().unwrap().clone();
    assert_eq!(&got[..target], &(1..=target as u64).collect::<Vec<_>>());
}

#[test]
fn sensor_qos_keeps_only_latest_sample() {
    let (received, callback) = sink();
    let mut node = Node::new("single/sensor").expect("node");
    node.create_subscriber("/single/sensor", Qos::Sensor, callback)
        .expect("subscriber");
    let publisher = node
        .create_publisher::<ImuMsg>("/single/sensor", Qos::Sensor)
        .expect("publisher");
    for seq in 0..100u64 {
        publisher
            .loan_uninit()
            .expect("loan")
            .write_payload(imu(seq))
            .send()
            .expect("send");
    }

    spin_until(&mut node, || !received.lock().unwrap().is_empty());

    let got = received.lock().unwrap().clone();
    assert_eq!(got, vec![99]);
}

#[test]
fn reliable_qos_queues_up_to_depth_and_never_blocks_publisher() {
    let (received, callback) = sink();
    let mut node = Node::new("single/reliable").expect("node");
    node.create_subscriber("/single/reliable", Qos::Reliable, callback)
        .expect("subscriber");
    let publisher = node
        .create_publisher::<ImuMsg>("/single/reliable", Qos::Reliable)
        .expect("publisher");
    let started = Instant::now();
    for seq in 0..40u64 {
        publisher
            .loan_uninit()
            .expect("loan")
            .write_payload(imu(seq))
            .send()
            .expect("publisher must not block on a slow consumer");
    }
    let publish_time = started.elapsed();

    // One busy wake-up handles a single sample, so a slow callback cannot monopolize the
    // waitset; the subscription re-arms itself while its queue still holds samples.
    node.spin_once(Duration::from_millis(100))
        .expect("spin_once");
    assert_eq!(received.lock().unwrap().len(), 1, "one sample per wake-up");

    spin_until(&mut node, || received.lock().unwrap().len() >= 16);

    let got = received.lock().unwrap().clone();
    assert_eq!(got, (0..16).collect::<Vec<u64>>());
    assert!(publish_time < Duration::from_secs(1));
}

#[test]
fn rejects_invalid_names_and_zero_period() {
    // iceoryx2 permits an empty node name (`NodeName::default()`), so this is not an error.
    assert!(Node::new("").is_ok());
    // `NodeName` strings only support ASCII code points < 128.
    assert!(Node::new("single/节点").is_err());

    let mut node = Node::new("single/validation").expect("node");
    assert!(node.create_timer(Duration::ZERO, || {}).is_err());
    assert!(node
        .create_publisher::<ImuMsg>("iox2://bad", Qos::Reliable)
        .is_err());
}
