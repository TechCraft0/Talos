//! Cross-process tests. Child processes are this very test binary re-executed with
//! `TALOS_IT_ROLE=<role>` and the `child_role` test selected with `--exact`.

use std::process::{Child, Command};
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use talos_core::{Node, Qos};
use talos_msgs::{ImuMsg, MsgHeader, TwistCmd};

const PERIOD: Duration = Duration::from_millis(5);
const DEADLINE: Duration = Duration::from_secs(20);

/// Serializes tests that inspect `/dev/shm`.
static SHM_LOCK: Mutex<()> = Mutex::new(());

type Received = Arc<Mutex<Vec<u64>>>;

fn imu(seq: u64) -> ImuMsg {
    ImuMsg {
        header: MsgHeader {
            seq,
            timestamp_ns: seq,
        },
        accel: [0.0; 3],
        gyro: [0.0; 3],
        orientation: [0.0, 0.0, 0.0, 1.0],
    }
}

fn spin_until(node: &mut Node, done: impl Fn() -> bool) {
    let deadline = Instant::now() + DEADLINE;
    while !done() {
        assert!(Instant::now() < deadline, "timed out waiting for events");
        node.spin_once(Duration::from_millis(50))
            .expect("spin_once");
    }
}

fn spawn_child(role: &str, topic: &str) -> Child {
    Command::new(std::env::current_exe().expect("current_exe"))
        .args(["--exact", "child_role", "--nocapture"])
        .env("TALOS_IT_ROLE", role)
        .env("TALOS_IT_TOPIC", topic)
        .stdout(std::process::Stdio::piped())
        .stderr(std::process::Stdio::piped())
        .spawn()
        .expect("spawn child")
}

/// Waits for the child and returns (success, combined output).
fn finish_child(mut child: Child) -> (bool, String) {
    let deadline = Instant::now() + DEADLINE;
    while child.try_wait().expect("try_wait").is_none() {
        if Instant::now() > deadline {
            unsafe { libc::kill(child.id() as i32, libc::SIGKILL) };
            child.wait().ok();
            panic!("child did not exit in time");
        }
        std::thread::sleep(Duration::from_millis(10));
    }
    let output = child.wait_with_output().expect("wait_with_output");
    (
        output.status.success(),
        format!(
            "{}{}",
            String::from_utf8_lossy(&output.stdout),
            String::from_utf8_lossy(&output.stderr)
        ),
    )
}

/// Every iceoryx2 file in `/dev/shm` except the domain-wide node counter
/// (`*.global_mgmt`), which iceoryx2 keeps on purpose (opened with `has_ownership(false)`).
fn shm_residue() -> Vec<String> {
    let mut names: Vec<String> = std::fs::read_dir("/dev/shm")
        .expect("read /dev/shm")
        .map(|e| e.expect("entry").file_name().to_string_lossy().into_owned())
        .filter(|n| n.starts_with("iox2_") && !n.ends_with(".global_mgmt"))
        .collect();
    names.sort();
    names
}

/// Spawns `spinner`, waits for its first heartbeat (proof that `spin()` is running and
/// the signal handler is installed), sends `signal`, asserts a clean exit and that every
/// shared-memory file is gone again.
fn assert_graceful_shutdown(signal: i32, topic: &str, node_name: &str) {
    let before = shm_residue();
    let beats = Arc::new(AtomicUsize::new(0));
    let beats_clone = beats.clone();
    let mut node = Node::new(node_name).expect("node");
    node.create_subscriber(topic, Qos::Sensor, move |_: &u64| {
        beats_clone.fetch_add(1, Ordering::SeqCst);
    })
    .expect("subscriber");

    let mut child = spawn_child("spinner", topic);
    spin_until(&mut node, || beats.load(Ordering::SeqCst) >= 1);
    assert!(
        child.try_wait().unwrap().is_none(),
        "spinner exited before the signal"
    );

    assert_eq!(
        unsafe { libc::kill(child.id() as i32, signal) },
        0,
        "kill failed"
    );
    let (success, output) = finish_child(child);
    assert!(success, "spinner exited with failure: {output}");

    drop(node);
    let deadline = Instant::now() + Duration::from_secs(5);
    while shm_residue() != before && Instant::now() < deadline {
        std::thread::sleep(Duration::from_millis(20));
    }
    assert_eq!(
        shm_residue(),
        before,
        "shared-memory residue after clean exit"
    );
}

#[test]
fn pub_sub_across_processes_and_child_exits_cleanly() {
    let received: Received = Arc::new(Mutex::new(Vec::new()));
    let sink = received.clone();
    let mut node = Node::new("cross/parent").expect("node");
    node.create_subscriber("/cross/data", Qos::Reliable, move |msg: &ImuMsg| {
        sink.lock().unwrap().push(msg.header.seq)
    })
    .expect("subscriber");
    let ack = node
        .create_publisher::<TwistCmd>("/cross/ack", Qos::Reliable)
        .expect("publisher");

    let child = spawn_child("publisher", "/cross/data");
    let target = 50;
    spin_until(&mut node, || received.lock().unwrap().len() >= target);

    ack.loan_uninit()
        .expect("loan")
        .write_payload(TwistCmd {
            header: MsgHeader {
                seq: 0,
                timestamp_ns: 0,
            },
            linear_x: 0.0,
            linear_y: 0.0,
            angular_z: 0.0,
        })
        .send()
        .expect("send ack");
    let (success, output) = finish_child(child);
    assert!(success, "publisher child failed: {output}");

    let got = received.lock().unwrap().clone();
    assert!(got.len() >= target);
    assert!(
        got.windows(2).all(|w| w[0] < w[1]),
        "sequence numbers must strictly increase: {got:?}"
    );
}

#[test]
fn sigterm_stops_spin_and_leaves_no_shared_memory() {
    let _guard = SHM_LOCK.lock().unwrap();
    assert_graceful_shutdown(libc::SIGTERM, "/cross/sigterm", "cross/sigterm-parent");
}

#[test]
fn sigint_stops_spin_and_leaves_no_shared_memory() {
    let _guard = SHM_LOCK.lock().unwrap();
    assert_graceful_shutdown(libc::SIGINT, "/cross/sigint", "cross/sigint-parent");
}

// ---- child roles -----------------------------------------------------------

#[test]
fn child_role() {
    let Ok(role) = std::env::var("TALOS_IT_ROLE") else {
        return;
    };
    let code = match role.as_str() {
        "publisher" => child_publisher(),
        "spinner" => child_spinner(),
        _ => 2,
    };
    std::process::exit(code);
}

fn child_publisher() -> i32 {
    let mut node = match Node::new("cross/publisher") {
        Ok(n) => n,
        Err(_) => return 3,
    };
    let publisher = match node.create_publisher::<ImuMsg>("/cross/data", Qos::Reliable) {
        Ok(p) => p,
        Err(_) => return 3,
    };
    let acked = Arc::new(AtomicBool::new(false));
    let acked_clone = acked.clone();
    if node
        .create_subscriber("/cross/ack", Qos::Reliable, move |_: &TwistCmd| {
            acked_clone.store(true, Ordering::SeqCst);
        })
        .is_err()
    {
        return 3;
    }
    let seq = Arc::new(AtomicUsize::new(0));
    let seq_clone = seq.clone();
    if node
        .create_timer(PERIOD, move || {
            let seq = seq_clone.fetch_add(1, Ordering::SeqCst) as u64;
            publisher
                .loan_uninit()
                .expect("loan")
                .write_payload(imu(seq))
                .send()
                .expect("send");
        })
        .is_err()
    {
        return 3;
    }

    let deadline = Instant::now() + DEADLINE;
    while !acked.load(Ordering::SeqCst) {
        if Instant::now() > deadline {
            return 1;
        }
        if node.spin_once(Duration::from_millis(50)).is_err() {
            return 4;
        }
    }
    0
}

fn child_spinner() -> i32 {
    let Ok(topic) = std::env::var("TALOS_IT_TOPIC") else {
        return 2;
    };
    let mut node = match Node::new("cross/spinner") {
        Ok(n) => n,
        Err(_) => return 3,
    };
    let publisher = match node.create_publisher::<u64>(topic.as_str(), Qos::Sensor) {
        Ok(p) => p,
        Err(_) => return 3,
    };
    let mut beat = 0u64;
    if node
        .create_timer(PERIOD, move || {
            beat += 1;
            publisher
                .loan_uninit()
                .expect("loan")
                .write_payload(beat)
                .send()
                .expect("send");
        })
        .is_err()
    {
        return 3;
    }
    match node.spin() {
        Ok(()) => 0,
        Err(_) => 5,
    }
}
