//! Bypass isolation gate.
//!
//! A 60 Hz publisher feeds a topic while the bridge streams to a WebSocket client that
//! stalls and then disconnects abruptly. The publisher must keep its cadence (no
//! backpressure), a fresh client must still receive frames, and the bridge process must not
//! grow without bound.

use std::path::PathBuf;
use std::process::{Child, Command, Stdio};
use std::thread;
use std::time::{Duration, Instant};

use futures_util::{SinkExt, StreamExt};
use serde_json::{json, Value};
use talos_core::context::Context;
use talos_core::raw::discover_type_name;
use talos_core::transport::{DynamicPublisher, Qos};
use talos_msgs::{Image, PixelFormat};
use tokio_tungstenite::tungstenite::Message;

const WIDTH: u32 = 320;
const HEIGHT: u32 = 240;

fn percentile(mut values: Vec<Duration>, percent: usize) -> Duration {
    assert!(!values.is_empty());
    values.sort();
    values[(values.len() * percent / 100).min(values.len() - 1)]
}

fn rss_kb(pid: u32) -> Option<u64> {
    let status = std::fs::read_to_string(format!("/proc/{pid}/status")).ok()?;
    status
        .lines()
        .find(|line| line.starts_with("VmRSS:"))
        .and_then(|line| line.split_whitespace().nth(1))
        .and_then(|value| value.parse().ok())
}

struct ChildGuard(Child);

impl Drop for ChildGuard {
    fn drop(&mut self) {
        let _ = self.0.kill();
        let _ = self.0.wait();
    }
}

fn free_port() -> u16 {
    let listener = std::net::TcpListener::bind("127.0.0.1:0").expect("bind ephemeral port");
    listener.local_addr().expect("local addr").port()
}

async fn connect(
    port: u16,
) -> tokio_tungstenite::WebSocketStream<tokio_tungstenite::MaybeTlsStream<tokio::net::TcpStream>> {
    for _ in 0..100 {
        if let Ok((socket, _)) =
            tokio_tungstenite::connect_async(format!("ws://127.0.0.1:{port}")).await
        {
            return socket;
        }
        tokio::time::sleep(Duration::from_millis(50)).await;
    }
    panic!("bridge websocket did not accept connections");
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn stalled_client_never_backpressures_publisher_and_bridge_memory_is_bounded() {
    let topic = format!("/talos/test/bridge-{}", std::process::id());
    let publisher_topic = topic.clone();

    let publisher = thread::spawn(move || -> (Vec<Duration>, Vec<Duration>) {
        let context = Context::create("bridge-publisher").expect("publisher node");
        let mut publisher = DynamicPublisher::<Image>::create(
            context.node(),
            &publisher_topic,
            Qos::Sensor,
            context.node_id(),
        )
        .expect("publisher");
        let metadata = Image::new(WIDTH, HEIGHT, WIDTH * 3, PixelFormat::Bgr8);
        let payload = vec![0x5Au8; (WIDTH * HEIGHT * 3) as usize];
        let mut send_costs = Vec::new();
        let mut intervals = Vec::new();
        let mut previous = Instant::now();
        let start = Instant::now();
        for step in 0..132u64 {
            let target = start + Duration::from_micros(step * 1_000_000 / 60);
            let now = Instant::now();
            if target > now {
                thread::sleep(target - now);
            }
            let before = Instant::now();
            intervals.push(before.saturating_duration_since(previous));
            previous = before;
            publisher.send(&metadata, &payload).expect("send");
            send_costs.push(before.elapsed());
        }
        (send_costs, intervals)
    });

    for _ in 0..100 {
        if matches!(discover_type_name(&topic), Ok(Some(_))) {
            break;
        }
        thread::sleep(Duration::from_millis(20));
    }
    assert!(
        matches!(discover_type_name(&topic), Ok(Some(_))),
        "publisher topic did not appear"
    );

    let port = free_port();
    let binary = PathBuf::from(env!("CARGO_BIN_EXE_talos-bridge"));
    let child = Command::new(binary)
        .args([
            "--topics",
            &topic,
            "--fps",
            "10",
            "--bind",
            &format!("127.0.0.1:{port}"),
        ])
        .stdout(Stdio::null())
        .stderr(Stdio::piped())
        .spawn()
        .expect("spawn talos-bridge");
    let child = ChildGuard(child);
    let pid = child.0.id();

    let mut stalled = connect(port).await;
    let server_info_msg = tokio::time::timeout(Duration::from_secs(2), stalled.next())
        .await
        .expect("serverInfo timeout")
        .expect("serverInfo message")
        .expect("serverInfo ok");
    let Message::Text(server_info_text) = server_info_msg else {
        panic!("expected serverInfo text");
    };
    let server_info: Value = serde_json::from_str(&server_info_text).expect("serverInfo json");
    assert_eq!(server_info["op"], "serverInfo");

    let advertise = tokio::time::timeout(Duration::from_secs(2), stalled.next())
        .await
        .expect("advertise timeout")
        .expect("advertise message")
        .expect("advertise ok");
    let Message::Text(advertise_text) = advertise else {
        panic!("expected advertise text");
    };
    let advertise_json: Value = serde_json::from_str(&advertise_text).expect("advertise json");
    assert_eq!(advertise_json["op"], "advertise");

    // Subscribe the stalled client so the bridge actively attempts to push frames to it.
    stalled
        .send(Message::Text(
            json!({"op": "subscribe", "subscriptions": [{"id": 1, "channelId": 1}]}).to_string(),
        ))
        .await
        .expect("send stalled subscribe");

    tokio::time::sleep(Duration::from_millis(300)).await;
    let baseline = rss_kb(pid).expect("bridge rss");

    // Stop reading while the publisher keeps running at 60 Hz.
    tokio::time::sleep(Duration::from_millis(800)).await;
    drop(stalled);

    tokio::time::sleep(Duration::from_millis(500)).await;
    let after_stall = rss_kb(pid).expect("bridge rss");

    // A fresh client negotiates handshake, subscribes with custom subscription id 7,
    // receives a valid Foxglove v1 binary frame, then unsubscribes cleanly.
    let mut fresh = connect(port).await;
    let _ = tokio::time::timeout(Duration::from_secs(2), fresh.next())
        .await
        .expect("fresh serverInfo timeout")
        .expect("fresh serverInfo")
        .expect("fresh serverInfo ok");
    let _ = tokio::time::timeout(Duration::from_secs(2), fresh.next())
        .await
        .expect("fresh advertise timeout")
        .expect("fresh advertise")
        .expect("fresh advertise ok");
    fresh
        .send(Message::Text(
            json!({"op": "subscribe", "subscriptions": [{"id": 7, "channelId": 1}]}).to_string(),
        ))
        .await
        .expect("send fresh subscribe");

    let frame = tokio::time::timeout(Duration::from_secs(5), async {
        while let Some(message) = fresh.next().await {
            let message = message.expect("client message");
            if let Message::Binary(bytes) = message {
                return bytes;
            }
        }
        panic!("websocket closed before a frame arrived");
    })
    .await
    .expect("frame timeout");
    assert_eq!(frame[0], 0x01, "Foxglove message data opcode");
    assert_eq!(
        u32::from_le_bytes(frame[1..5].try_into().unwrap()),
        7,
        "Foxglove v1 subscription id"
    );
    let timestamp_ns = u64::from_le_bytes(frame[5..13].try_into().unwrap());
    assert!(timestamp_ns > 0, "Foxglove v1 timestamp_ns missing");
    let payload: Value = serde_json::from_slice(&frame[13..]).expect("frame json");
    assert_eq!(payload["format"], "jpeg");
    assert!(
        payload["data"]
            .as_str()
            .map(|data| !data.is_empty())
            .unwrap_or(false),
        "jpeg data missing"
    );

    fresh
        .send(Message::Text(
            json!({"op": "unsubscribe", "subscriptionIds": [7]}).to_string(),
        ))
        .await
        .expect("send fresh unsubscribe");

    let (send_costs, intervals) = publisher.join().expect("publisher thread");
    let send_p99 = percentile(send_costs, 99);
    let interval_p99 = percentile(intervals, 99);
    assert!(
        send_p99 < Duration::from_millis(10),
        "publisher send blocked: p99 = {send_p99:?}"
    );
    assert!(
        interval_p99 < Duration::from_millis(40),
        "publisher cadence jitter: p99 interval = {interval_p99:?}"
    );

    tokio::time::sleep(Duration::from_millis(500)).await;
    let final_rss = rss_kb(pid).expect("bridge rss");
    let growth_kb = final_rss.saturating_sub(after_stall.min(baseline));
    assert!(growth_kb < 64 * 1024, "bridge RSS grew by {growth_kb} KiB");
}
