//! Phase 3 gate tests: supervisor self-healing, PID/PGID cascade, `/dev/shm`
//! reclamation and the schema-less MCAP record/play loop.

use std::fs;
use std::path::{Path, PathBuf};
use std::process::{Child, Command, Stdio};
use std::sync::Mutex;
use std::time::{Duration, Instant};

use anyhow::{bail, Context, Result};
use iceoryx2::service::static_config::message_type_details::{TypeDetail, TypeVariant};
use talos_abi::{type_hash, MetaKind, MsgHeader, TypeHash};
use talos_cli::observe::{self, RawPublisher, RawSubscriber, TypeDetailsRecord};

const TALOS: &str = env!("CARGO_BIN_EXE_talos");
static SERIAL: Mutex<()> = Mutex::new(());

fn unique_dir(tag: &str) -> PathBuf {
    let nanos = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .unwrap()
        .as_nanos();
    let dir = std::env::temp_dir().join(format!("talos-it-{tag}-{}-{nanos}", std::process::id()));
    fs::create_dir_all(&dir).unwrap();
    dir
}

fn write(path: &Path, contents: &str) {
    fs::write(path, contents).unwrap();
}

fn read_pid(path: &Path) -> Option<i32> {
    fs::read_to_string(path)
        .ok()
        .and_then(|text| text.trim().parse().ok())
}

fn alive(pid: i32) -> bool {
    // SAFETY: signal 0 only performs an existence/permission check.
    unsafe { libc::kill(pid, 0) == 0 }
}

fn wait_until(timeout: Duration, mut predicate: impl FnMut() -> bool) -> bool {
    let deadline = Instant::now() + timeout;
    while Instant::now() < deadline {
        if predicate() {
            return true;
        }
        std::thread::sleep(Duration::from_millis(20));
    }
    false
}

fn kill(pid: i32, signal: i32) {
    // SAFETY: best-effort signal delivery to a known test process.
    unsafe {
        libc::kill(pid, signal);
    }
}

#[test]
fn supervisor_restarts_worker_and_cascades_on_sigkill() -> Result<()> {
    let _guard = SERIAL.lock().unwrap_or_else(|error| error.into_inner());
    let dir = unique_dir("supervisor");
    let worker_pid = dir.join("worker.pid");
    let counter = dir.join("counter");
    write(
        &dir.join("topology.toml"),
        &format!(
            r#"
[[node]]
name = "worker"
command = ["/bin/sh", "-c", "echo $$ > {worker}; exec sleep 1000"]
restart = "always"
backoff_ms = 50
max_backoff_ms = 500

[[node]]
name = "upstream"
command = ["/bin/sh", "-c", "i=0; while true; do i=$((i+1)); echo $i > {counter}; sleep 0.02; done"]
restart = "never"
"#,
            worker = worker_pid.display(),
            counter = counter.display()
        ),
    );
    write(&dir.join("profile.toml"), "topology = \"topology.toml\"\n");

    let mut supervisor = Command::new(TALOS)
        .arg("up")
        .arg(dir.join("profile.toml"))
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .spawn()
        .context("spawn talos up")?;
    let supervisor_pid = supervisor.id() as i32;

    assert!(
        wait_until(Duration::from_secs(5), || read_pid(&worker_pid).is_some()
            && fs::read_to_string(&counter).is_ok()),
        "nodes did not start"
    );
    let first_worker = read_pid(&worker_pid).unwrap();
    let before: u64 = fs::read_to_string(&counter)?.trim().parse()?;
    assert!(alive(first_worker));

    kill(first_worker, libc::SIGKILL);
    assert!(
        wait_until(Duration::from_secs(5), || {
            read_pid(&worker_pid).is_some_and(|pid| pid != first_worker && alive(pid))
        }),
        "worker was not restarted after SIGKILL"
    );
    let second_worker = read_pid(&worker_pid).unwrap();
    let after: u64 = fs::read_to_string(&counter)?.trim().parse()?;
    assert!(
        after > before,
        "upstream node stalled while the worker was restarted ({before} -> {after})"
    );

    kill(supervisor_pid, libc::SIGKILL);
    let _ = supervisor.wait();
    assert!(
        wait_until(Duration::from_secs(5), || !alive(first_worker)
            && !alive(second_worker)),
        "children survived a SIGKILL of the supervisor"
    );
    let frozen: u64 = fs::read_to_string(&counter)?.trim().parse()?;
    std::thread::sleep(Duration::from_millis(150));
    let still: u64 = fs::read_to_string(&counter)?.trim().parse()?;
    assert_eq!(frozen, still, "upstream survived the supervisor");
    assert!(!alive(supervisor_pid));

    let _ = fs::remove_dir_all(&dir);
    Ok(())
}

#[test]
fn supervisor_stops_term_resistant_group_member_after_leader_exits() -> Result<()> {
    let _guard = SERIAL.lock().unwrap_or_else(|error| error.into_inner());
    for signal in [libc::SIGINT, libc::SIGTERM] {
        let dir = unique_dir("shutdown-group");
        let helper_pid = dir.join("helper.pid");
        write(
            &dir.join("topology.toml"),
            &format!(
                r#"
[[node]]
name = "worker"
command = ["/bin/sh", "-c", "(trap '' TERM; exec /bin/sh -c 'echo $$ > {helper}; exec sleep 1000') & wait"]
restart = "never"
"#,
                helper = helper_pid.display(),
            ),
        );
        write(&dir.join("profile.toml"), "topology = \"topology.toml\"\n");
        let mut supervisor = Command::new(TALOS)
            .arg("up")
            .arg(dir.join("profile.toml"))
            .stdout(Stdio::null())
            .stderr(Stdio::null())
            .spawn()?;
        let started = wait_until(Duration::from_secs(5), || read_pid(&helper_pid).is_some());
        kill(supervisor.id() as i32, signal);
        let exited = wait_with_timeout(&mut supervisor, Duration::from_secs(5));
        let stopped = read_pid(&helper_pid).is_some_and(|pid| {
            let stopped = wait_until(Duration::from_secs(1), || {
                fs::read_to_string(format!("/proc/{pid}/stat")).map_or(true, |stat| {
                    // A killed orphan may remain a zombie until its new parent reaps it.
                    stat.rsplit_once(") ")
                        .is_some_and(|(_, tail)| tail.starts_with("Z "))
                })
            });
            if !stopped {
                kill(pid, libc::SIGKILL);
            }
            stopped
        });
        let _ = fs::remove_dir_all(&dir);
        assert!(started, "helper did not start for shutdown signal {signal}");
        exited?;
        assert!(supervisor.wait()?.success());
        assert!(stopped, "helper survived shutdown signal {signal}");
    }
    Ok(())
}

#[test]
fn orphan_shm_is_reclaimed_on_next_start() -> Result<()> {
    let _guard = SERIAL.lock().unwrap_or_else(|error| error.into_inner());
    let dir = unique_dir("shm");
    let node_pid = dir.join("node.pid");
    write(
        &dir.join("topology.toml"),
        &format!(
            r#"
[[node]]
name = "sleeper"
command = ["/bin/sh", "-c", "echo $$ > {pid}; exec sleep 1000"]
restart = "never"
"#,
            pid = node_pid.display()
        ),
    );
    write(&dir.join("profile.toml"), "topology = \"topology.toml\"\n");
    write(&dir.join("empty.toml"), "node = []\n");
    write(
        &dir.join("empty-profile.toml"),
        "topology = \"empty.toml\"\n",
    );

    let mut supervisor = Command::new(TALOS)
        .arg("up")
        .arg(dir.join("profile.toml"))
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .spawn()?;
    assert!(wait_until(Duration::from_secs(5), || read_pid(&node_pid).is_some()));
    let child = read_pid(&node_pid).unwrap();

    kill(supervisor.id() as i32, libc::SIGKILL);
    let _ = supervisor.wait();
    assert!(wait_until(Duration::from_secs(5), || !alive(child)));

    // Simulate the SIGKILL leftovers: unreferenced iceoryx2 segments.
    let orphans: Vec<String> = (0..3)
        .map(|index| {
            let name = format!("iox2_it_orphan_{}_{}", std::process::id(), index);
            create_shm(&name);
            name
        })
        .collect();
    for name in &orphans {
        assert!(Path::new("/dev/shm").join(name).exists(), "{name} missing");
    }

    let mut reclaimer = Command::new(TALOS)
        .arg("up")
        .arg(dir.join("empty-profile.toml"))
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .spawn()?;
    let cleaned = wait_until(Duration::from_secs(5), || {
        orphans
            .iter()
            .all(|name| !Path::new("/dev/shm").join(name).exists())
    });
    kill(reclaimer.id() as i32, libc::SIGTERM);
    let _ = reclaimer.wait();
    assert!(cleaned, "orphan /dev/shm segments were not reclaimed");
    for name in &orphans {
        assert!(!Path::new("/dev/shm").join(name).exists());
    }

    let _ = fs::remove_dir_all(&dir);
    Ok(())
}

fn create_shm(name: &str) {
    let name = std::ffi::CString::new(format!("/{name}")).unwrap();
    // SAFETY: valid NUL-terminated name; the returned fd is closed immediately.
    unsafe {
        let fd = libc::shm_open(name.as_ptr(), libc::O_CREAT | libc::O_RDWR, 0o600);
        assert!(
            fd >= 0,
            "shm_open failed: {}",
            std::io::Error::last_os_error()
        );
        libc::close(fd);
    }
}

const FIXED_TYPE_NAME: &str = "talos.test.FixedSample";
const FIXED_TYPE_HASH: u64 = type_hash(FIXED_TYPE_NAME);
const FIXED_MESSAGE_SIZE: usize = 128;

#[repr(C, align(64))]
#[derive(Clone, Copy, Debug)]
struct DynamicMeta {
    width: u32,
    height: u32,
    stride: u32,
    padding: [u8; 52],
}

impl TypeHash for DynamicMeta {
    const TYPE_NAME: &'static str = "talos.test.DynamicMeta";
    const TYPE_HASH: u64 = type_hash(Self::TYPE_NAME);
}

impl talos_abi::DynamicMsg for DynamicMeta {
    const META_KIND: MetaKind = MetaKind::Image;
}

#[test]
fn mcap_record_preflight_preserves_existing_output() -> Result<()> {
    let _guard = SERIAL.lock().unwrap_or_else(|error| error.into_inner());
    let dir = unique_dir("mcap-preflight");
    let file = dir.join("existing.mcap");
    let original = b"previous recording";
    let node = observe::create_node("it-mcap-preflight")?;
    let topic = format!("/it/mcap/preflight-{}", std::process::id());
    let _publisher = RawPublisher::open_or_create(&node, &topic, &dynamic_details(), None, None)?;
    let absent_topic = format!("{topic}/absent");
    let absent_attachment = dir.join("absent.toml");

    for (topic, attachment, error) in [
        (absent_topic.as_str(), None, "is not active"),
        (
            topic.as_str(),
            Some(absent_attachment),
            "unable to read attachment",
        ),
    ] {
        fs::write(&file, original)?;
        let mut command = Command::new(TALOS);
        command.args(["record", "--topic", topic, "--duration", "0"]);
        command.arg("--output").arg(&file);
        if let Some(attachment) = attachment {
            command.arg("--attach").arg(attachment);
        }
        let result = command.output()?;
        assert!(!result.status.success());
        let stderr = String::from_utf8_lossy(&result.stderr);
        assert!(stderr.contains(error), "unexpected diagnostic: {stderr}");
        assert_eq!(fs::read(&file)?, original, "preflight altered the output");
    }
    fs::remove_dir_all(dir)?;
    Ok(())
}

#[test]
fn mcap_record_play_roundtrip_preserves_raw_slices() -> Result<()> {
    let _guard = SERIAL.lock().unwrap_or_else(|error| error.into_inner());
    let dir = unique_dir("mcap");
    let output = dir.join("run.mcap");
    let suffix = std::process::id();
    let dynamic_topic = format!("/it/mcap/dynamic-{suffix}");
    let fixed_topic = format!("/it/mcap/fixed-{suffix}");

    let node = observe::create_node("it-mcap")?;
    let details = TypeDetailsRecord {
        payload: TypeDetail::__internal_new_from_parts(TypeVariant::Dynamic, "[u8]", 1, 64)
            .unwrap(),
        user_header: TypeDetail::__internal_new_from_parts(TypeVariant::FixedSize, "()", 0, 1)
            .unwrap(),
    };
    // Both topics are created with a queue-friendly subscriber capacity so the record/play
    // roundtrip is not at the mercy of CI scheduler jitter (sensor QoS is drop-oldest with a
    // 1-deep queue).
    let fixed_details = TypeDetailsRecord {
        payload: TypeDetail::__internal_new_from_parts(
            TypeVariant::FixedSize,
            FIXED_TYPE_NAME,
            FIXED_MESSAGE_SIZE,
            64,
        )
        .unwrap(),
        user_header: TypeDetail::__internal_new_from_parts(TypeVariant::FixedSize, "()", 0, 1)
            .unwrap(),
    };
    let dynamic_publisher = RawPublisher::open_or_create(
        &node,
        &dynamic_topic,
        &details,
        Some(DynamicMeta::TYPE_NAME),
        Some(DynamicMeta::TYPE_HASH),
    )?;
    let fixed_publisher = RawPublisher::open_or_create(
        &node,
        &fixed_topic,
        &fixed_details,
        Some(FIXED_TYPE_NAME),
        Some(FIXED_TYPE_HASH),
    )?;

    let mut recorder = Command::new(TALOS)
        .arg("record")
        .arg("--topic")
        .arg(format!("{dynamic_topic},{fixed_topic}"))
        .arg("--output")
        .arg(&output)
        .arg("--duration")
        .arg("2")
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .spawn()
        .context("spawn talos record")?;

    // Wait for the recorder to actually attach both subscriptions instead of guessing
    // with a fixed sleep: a slow CI runner would otherwise lose the first samples.
    assert!(
        wait_until(Duration::from_secs(5), || {
            observe::scan_topics(&node).is_ok_and(|topics| {
                topics
                    .iter()
                    .any(|entry| entry.name == dynamic_topic && entry.subscribers >= 1)
                    && topics
                        .iter()
                        .any(|entry| entry.name == fixed_topic && entry.subscribers >= 1)
            })
        }),
        "talos record did not attach to both topics"
    );

    let mut expected_dynamic = Vec::new();
    for index in 0..20u64 {
        let mut raw = vec![0u8; 128 + 8];
        let header = MsgHeader::new(DynamicMeta::TYPE_HASH, index, observe::monotonic_ns());
        // SAFETY: `raw` is 136 bytes and correctly sized for a header plus payload.
        unsafe {
            std::ptr::write_unaligned(raw.as_mut_ptr().cast::<MsgHeader>(), header);
        }
        raw[128..].copy_from_slice(&index.to_le_bytes());
        dynamic_publisher.send_raw(&raw)?;
        expected_dynamic.push(raw);

        let mut fixed_raw = vec![0u8; FIXED_MESSAGE_SIZE];
        let header = MsgHeader::new(FIXED_TYPE_HASH, index, observe::monotonic_ns());
        // SAFETY: `fixed_raw` is 128 bytes, correctly sized for the header plus fields.
        unsafe {
            std::ptr::write_unaligned(fixed_raw.as_mut_ptr().cast::<MsgHeader>(), header);
        }
        fixed_raw[64..72].copy_from_slice(&index.to_ne_bytes());
        fixed_publisher.send_raw(&fixed_raw)?;
        std::thread::sleep(Duration::from_millis(20));
    }

    let recorded = wait_with_timeout(&mut recorder, Duration::from_secs(10))?;
    assert!(recorded, "talos record did not exit after --duration");
    assert!(output.exists(), "MCAP file was not created");

    let dynamic_subscriber = RawSubscriber::open_with_buffer(&node, &dynamic_topic, &details, 16)?;
    let fixed_info = observe::scan_topics(&node)?
        .into_iter()
        .find(|topic| topic.name == fixed_topic)
        .context("fixed topic vanished")?;
    let fixed_subscriber =
        RawSubscriber::open_with_buffer(&node, &fixed_topic, &fixed_info.details, 16)?;

    let mut player = Command::new(TALOS)
        .arg("play")
        .arg(&output)
        .arg("--rate")
        .arg("1")
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .spawn()
        .context("spawn talos play")?;

    let mut dynamic_seqs = Vec::new();
    let mut fixed_values = Vec::new();
    let mut first_receive: Option<Instant> = None;
    let mut last_receive: Option<Instant> = None;
    let deadline = Instant::now() + Duration::from_secs(10);
    let mut player_done = false;
    let mut idle = Instant::now();
    while Instant::now() < deadline {
        let mut progressed = false;
        while let Some(sample) = dynamic_subscriber.receive()? {
            let raw = observe::sample_bytes(&sample);
            let header = observe::read_header(raw).context("dynamic header")?;
            dynamic_seqs.push(header.seq);
            assert_eq!(
                &raw[128..],
                &(header.seq).to_le_bytes(),
                "dynamic payload corrupted in roundtrip"
            );
            progressed = true;
        }
        while let Some(sample) = fixed_subscriber.receive()? {
            let raw = observe::sample_bytes(&sample);
            let header = observe::read_header(raw).context("fixed header")?;
            let value = u64::from_ne_bytes(raw[64..72].try_into().unwrap());
            fixed_values.push(value);
            assert_eq!(header.seq, value, "fixed sequence mismatch");
            progressed = true;
        }
        if progressed {
            let now = Instant::now();
            first_receive.get_or_insert(now);
            last_receive = Some(now);
            idle = now;
        }
        if player_done && idle.elapsed() > Duration::from_millis(500) {
            break;
        }
        if !player_done {
            player_done = player.try_wait()?.is_some();
        }
        std::thread::sleep(Duration::from_millis(2));
    }
    if player.try_wait()?.is_none() {
        kill(player.id() as i32, libc::SIGKILL);
        let _ = player.wait();
    }

    assert_eq!(dynamic_seqs.len(), 20, "dynamic replay count mismatch");
    assert_eq!(fixed_values.len(), 20, "fixed replay count mismatch");
    assert_eq!(dynamic_seqs, (0..20).collect::<Vec<_>>());
    assert_eq!(fixed_values, (0..20).collect::<Vec<_>>());
    let span = last_receive.context("no playback samples")?
        - first_receive.context("no playback samples")?;
    assert!(
        span >= Duration::from_millis(250),
        "playback ignored original timestamps (span {span:?})"
    );

    let _ = fs::remove_dir_all(&dir);
    Ok(())
}

fn wait_with_timeout(child: &mut Child, timeout: Duration) -> Result<bool> {
    let deadline = Instant::now() + timeout;
    while Instant::now() < deadline {
        if child.try_wait()?.is_some() {
            return Ok(true);
        }
        std::thread::sleep(Duration::from_millis(20));
    }
    if child.try_wait()?.is_none() {
        kill(child.id() as i32, libc::SIGKILL);
        let _ = child.wait();
        bail!("process {} did not exit in time", child.id());
    }
    Ok(true)
}

#[test]
fn list_reports_topics_or_empty_state() -> Result<()> {
    let output = Command::new(TALOS).arg("list").output()?;
    assert!(
        output.status.success(),
        "`talos list` exited with {}: {}",
        output.status,
        String::from_utf8_lossy(&output.stderr)
    );
    let stdout = String::from_utf8_lossy(&output.stdout);
    assert!(
        stdout.contains("no active publish-subscribe topics") || stdout.contains("TOPIC"),
        "unexpected `talos list` output: {stdout}"
    );
    Ok(())
}

fn dynamic_details() -> TypeDetailsRecord {
    TypeDetailsRecord {
        payload: TypeDetail::__internal_new_from_parts(TypeVariant::Dynamic, "[u8]", 1, 64)
            .unwrap(),
        user_header: TypeDetail::__internal_new_from_parts(TypeVariant::FixedSize, "()", 0, 1)
            .unwrap(),
    }
}

#[test]
fn mcap_play_exits_on_sigterm_during_message_gap() -> Result<()> {
    let _guard = SERIAL.lock().unwrap_or_else(|error| error.into_inner());
    let dir = unique_dir("mcap-interrupt");
    let file = dir.join("gap.mcap");
    let topic = format!("/it/mcap/gap-{}", std::process::id());
    let details = dynamic_details();
    let mut writer = mcap::Writer::new(fs::File::create(&file)?)?;
    let channel_id = writer.add_channel(0, &topic, "talos.abi", &details.to_metadata())?;
    for (sequence, log_time) in [0, 30_000_000_000].into_iter().enumerate() {
        writer.write_to_known_channel(
            &mcap::records::MessageHeader {
                channel_id,
                sequence: sequence as u32,
                log_time,
                publish_time: log_time,
            },
            &[0; 128],
        )?;
    }
    writer.finish()?;
    drop(writer);

    let node = observe::create_node("it-mcap-interrupt")?;
    let _topic_owner = RawPublisher::open_or_create(&node, &topic, &details, None, None)?;
    let subscriber = RawSubscriber::open_with_buffer(&node, &topic, &details, 2)?;
    let mut player = Command::new(TALOS)
        .arg("play")
        .arg(&file)
        .stdout(Stdio::piped())
        .spawn()?;
    let started = wait_until(Duration::from_secs(5), || {
        subscriber.receive().is_ok_and(|sample| sample.is_some())
    });
    // Ensure SIGTERM arrives while the player is waiting for the second frame.
    std::thread::sleep(Duration::from_millis(100));
    kill(player.id() as i32, libc::SIGTERM);
    let exited = wait_with_timeout(&mut player, Duration::from_secs(2));
    let output = player.wait_with_output()?;
    fs::remove_dir_all(dir)?;
    assert!(started, "talos play did not publish the first frame");
    assert!(exited?, "talos play did not stop during the message gap");
    assert!(
        output.status.success(),
        "talos play exited with {}",
        output.status
    );
    assert!(
        String::from_utf8_lossy(&output.stdout).contains("replayed 1 messages"),
        "unexpected playback output: {:?}",
        output.stdout
    );
    assert!(
        subscriber.receive()?.is_none(),
        "received frame after SIGTERM"
    );
    Ok(())
}

#[test]
fn hz_reports_rate_for_active_topic() -> Result<()> {
    let _guard = SERIAL.lock().unwrap_or_else(|error| error.into_inner());
    let nanos = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)?
        .as_nanos();
    let topic = format!("/it/hz/dynamic-{}-{nanos}", std::process::id());

    let node = observe::create_node(&format!("it-hz-{nanos}"))?;
    let details = dynamic_details();
    let publisher = RawPublisher::open_or_create(
        &node,
        &topic,
        &details,
        Some(DynamicMeta::TYPE_NAME),
        Some(DynamicMeta::TYPE_HASH),
    )?;

    let hz = Command::new(TALOS)
        .arg("hz")
        .arg(&topic)
        .arg("--latency")
        .arg("--duration")
        .arg("2")
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .context("spawn talos hz")?;

    // Give `hz` time to discover the topic and attach its subscription.
    std::thread::sleep(Duration::from_millis(400));
    for index in 0..30u64 {
        let mut raw = vec![0u8; 128 + 8];
        let header = MsgHeader::new(DynamicMeta::TYPE_HASH, index, observe::monotonic_ns());
        // SAFETY: `raw` is 136 bytes and correctly sized for a header plus payload.
        unsafe {
            std::ptr::write_unaligned(raw.as_mut_ptr().cast::<MsgHeader>(), header);
        }
        raw[128..].copy_from_slice(&index.to_le_bytes());
        // The reader may exit before the last frames; drops are accounted for by `hz`.
        let _ = publisher.send_raw(&raw);
        std::thread::sleep(Duration::from_millis(50));
    }

    let output = hz.wait_with_output()?;
    assert!(
        output.status.success(),
        "`talos hz` exited with {}: {}",
        output.status,
        String::from_utf8_lossy(&output.stderr)
    );
    let stdout = String::from_utf8_lossy(&output.stdout);
    assert!(
        stdout.contains(&topic) && stdout.contains("Hz"),
        "`talos hz` did not report a rate: {stdout}"
    );
    assert!(
        stdout.contains("latency P50="),
        "`talos hz --latency` did not report percentiles: {stdout}"
    );
    Ok(())
}

#[test]
fn hz_rejects_unknown_topic() -> Result<()> {
    let missing = format!("/it/missing-{}", std::process::id());
    let output = Command::new(TALOS)
        .arg("hz")
        .arg(&missing)
        .arg("--duration")
        .arg("1")
        .output()?;
    assert!(
        !output.status.success(),
        "`talos hz` accepted a missing topic: {}",
        String::from_utf8_lossy(&output.stdout)
    );
    let stderr = String::from_utf8_lossy(&output.stderr);
    assert!(
        stderr.contains("is not active"),
        "unexpected error for a missing topic: {stderr}"
    );
    Ok(())
}

#[test]
fn top_prints_header_and_exits() -> Result<()> {
    let output = Command::new(TALOS)
        .arg("top")
        .arg("--duration")
        .arg("1")
        .output()?;
    assert!(
        output.status.success(),
        "`talos top` exited with {}: {}",
        output.status,
        String::from_utf8_lossy(&output.stderr)
    );
    let stdout = String::from_utf8_lossy(&output.stdout);
    assert!(
        stdout.contains("NODE_ID") && stdout.contains("RSS(KB)"),
        "`talos top` did not print its header: {stdout}"
    );
    Ok(())
}

#[test]
fn mcap_zstd_record_embeds_metadata_and_replays_losslessly() -> Result<()> {
    let _guard = SERIAL.lock().unwrap_or_else(|error| error.into_inner());
    let dir = unique_dir("mcap-zstd");
    let output = dir.join("compressed.mcap");
    let config_file = dir.join("lidar.json");
    fs::write(&config_file, r#"{"sensor":"hesai-64","bound_m":0.02}"#)?;

    let topic = format!("/it/zstd-{}", std::process::id());
    let node = observe::create_node("it-mcap-zstd")?;
    let details = TypeDetailsRecord {
        payload: TypeDetail::__internal_new_from_parts(TypeVariant::Dynamic, "[u8]", 1, 64)
            .unwrap(),
        user_header: TypeDetail::__internal_new_from_parts(TypeVariant::FixedSize, "()", 0, 1)
            .unwrap(),
    };
    let publisher = RawPublisher::open_or_create(
        &node,
        &topic,
        &details,
        Some(DynamicMeta::TYPE_NAME),
        Some(DynamicMeta::TYPE_HASH),
    )?;

    let mut recorder = Command::new(TALOS)
        .args([
            "record",
            "--topic",
            &topic,
            "--compress",
            "zstd",
            "--attach",
        ])
        .arg(&config_file)
        .arg("--output")
        .arg(&output)
        .args(["--duration", "2"])
        .stdout(Stdio::null())
        .stderr(Stdio::piped())
        .spawn()
        .context("spawn zstd talos record")?;

    assert!(
        wait_until(Duration::from_secs(5), || {
            observe::scan_topics(&node).is_ok_and(|topics| {
                topics
                    .iter()
                    .any(|entry| entry.name == topic && entry.subscribers >= 1)
            })
        }),
        "zstd recorder did not attach"
    );

    for index in 0..10u64 {
        let mut raw = vec![0xABu8; 128 + 2048];
        let header = MsgHeader::new(DynamicMeta::TYPE_HASH, index, observe::monotonic_ns());
        // SAFETY: `raw` is 2176 bytes and large enough for `MsgHeader`.
        unsafe {
            std::ptr::write_unaligned(raw.as_mut_ptr().cast::<MsgHeader>(), header);
        }
        raw[128..136].copy_from_slice(&index.to_le_bytes());
        publisher.send_raw(&raw)?;
        std::thread::sleep(Duration::from_millis(15));
    }

    assert!(
        wait_with_timeout(&mut recorder, Duration::from_secs(10))?,
        "zstd talos record did not exit"
    );

    let bytes = fs::read(&output)?;
    let summary = mcap::Summary::read(&bytes)?.context("MCAP summary missing")?;
    assert!(
        summary
            .chunk_indexes
            .iter()
            .any(|chunk| chunk.compression == "zstd"),
        "expected zstd-compressed MCAP chunks"
    );
    assert!(
        summary
            .metadata_indexes
            .iter()
            .any(|meta| meta.name == "talos.recording"),
        "expected self-contained talos.recording metadata"
    );
    assert!(
        summary
            .attachment_indexes
            .iter()
            .any(|att| att.name == "lidar.json" && att.media_type == "application/json"),
        "expected attached lidar.json in MCAP"
    );

    // Verify lossless replay from the zstd-compressed MCAP via `talos play`.
    let subscriber = RawSubscriber::open_with_buffer(&node, &topic, &details, 16)?;
    let mut player = Command::new(TALOS)
        .arg("play")
        .arg(&output)
        .args(["--rate", "4"])
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .spawn()
        .context("spawn talos play on zstd mcap")?;

    let mut seqs = Vec::new();
    let deadline = Instant::now() + Duration::from_secs(10);
    while seqs.len() < 10 && Instant::now() < deadline {
        if let Some(sample) = subscriber.receive()? {
            let raw = observe::sample_bytes(&sample);
            let header = observe::read_header(raw).context("zstd replay header")?;
            assert_eq!(&raw[128..136], &header.seq.to_le_bytes());
            seqs.push(header.seq);
        } else {
            std::thread::sleep(Duration::from_millis(2));
        }
    }
    let _ = wait_with_timeout(&mut player, Duration::from_secs(5));
    assert_eq!(seqs, (0..10).collect::<Vec<_>>());

    let _ = fs::remove_dir_all(&dir);
    Ok(())
}
