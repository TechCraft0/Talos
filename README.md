# Talos

**Talos** is a minimal, real-time, zero-copy robot communication framework written in
100% Rust. It provides a ROS 2-style API (`Node` / `Publisher` / `Subscriber` / `Timer` /
QoS) on top of [iceoryx2](https://iceoryx2.io/) shared memory, with no ROS installation and no
ROS/C++ build stack.

Current release: **v0.3.0** (Ubuntu 22.04 Docker simulation environment, real-time latency
validation, Livox bag replay and Rerun visualization). The v0.4 development line adds the
pure-Rust `lidar_perception` node; v0.5a adds `lidar_tracker` and the complete
bag -> perception -> tracking -> Rerun loop; v0.5b adds the YOLOv8 2D `vision_detector`;
v0.6 adds sectorized ground segmentation, an ego robot/heading, RF-DETR CUDA inference and
wall/yaw filtering in the tracker.

## Live demo

```bash
./scripts/live.sh start     # Rerun Viewer + 5-node full stack (loops the bag)
./scripts/live.sh status    # topics + web viewer URL
./scripts/live.sh stop      # stop stack and Viewer
```

The script fetches the ONNX assets on first use, installs `rerun-sdk==0.28.2` if needed,
builds the release binaries (first start only; `start --build` after code changes), opens a
native Viewer on `$DISPLAY`, and serves <http://127.0.0.1:9090>. The stack runs with
`--network host`, so `talos_viz --connect 127.0.0.1:9876` reaches the host Viewer.

## Why Talos

- **Zero-copy by design** — payloads are written directly into loaned shared memory with
  `Publisher::loan_uninit()` + `ptr::write` / `ptr::copy_nonoverlapping`, then published
  without a heap or IPC copy. The 15 MiB `Image2448x2048` frame is never materialized on the
  stack.
- **Single-process-like latency across processes** — system-wide `CLOCK_MONOTONIC`
  timestamps and iceoryx2 `WaitSet` event handling, measured down to a few microseconds in
  the real-time container configuration below.
- **No async runtime in the core** — `Node::spin()` is driven by the native iceoryx2
  `WaitSet`; `talos-core` does not pull in tokio.
- **ROS 1 bag replay** — a pure-Rust reader for the Livox ROS 1 bags replays IMU, camera and
  LiDAR streams (`bag_player`).
- **Rerun visualization** — `talos_viz` streams the three sensor topics to a local Rerun
  Viewer or a `.rrd` file.
- **One-command field simulation** — `talos launch` starts a multi-node graph with colored
  output prefixes and graceful SIGTERM shutdown.

## Workspace

```text
crates/
  talos-msgs/     #[repr(C)] zero-copy message definitions (ZeroCopySend)
  talos-core/     Node, Publisher, Subscriber, Timer, QoS, WaitSet executor
  talos-cli/      `talos launch`, `talos list`, `talos hz`
examples/
  sensor_sim/     100 Hz IMU + 30 Hz 640x480 camera simulator
  algo_sim/       latency statistics + /cmd/vel control publisher
  bag_player/     Livox and M2DGR ROS 1 bag replay (IMU, image, LiDAR)
  lidar_perception/ pure-Rust ROI + RANSAC ground + BEV clustering + 3D boxes
  lidar_tracker/  CV-Kalman multi-object tracker with Hungarian association
  vision_detector/ YOLOv8 / RF-DETR 2D detector (ONNX Runtime CPU/CUDA via `ort`)
  talos_viz/      Rerun point clouds / camera / 2D+3D boxes / tracks
docker/           Ubuntu 22.04 real-time simulation image
config/           launch.toml, launch_bag.toml
scripts/          verify_v01.sh, rt_latency.sh, bag inspection tool
```

### Core design

```text
application
   │  Node / Publisher / Subscriber / Timer
   ▼
talos-core  ── iceoryx2 WaitSet + PUB/SUB services + companion Event services
   │
   ▼
iceoryx2 shared memory (/dev/shm)
```

`Qos::Sensor` uses a one-sample subscriber queue with safe overflow (latest frame wins and a
slow consumer never blocks the publisher). `Qos::Reliable` keeps a 16-sample queue for control
commands. The core supports up to 8 publishers/subscribers per service.

## Docker quick start

Requirements: Linux, Docker Engine with Compose v2, and enough disk for the Rust dependency
cache. The image is based on `ubuntu:22.04` and installs stable Rust (rustc >= 1.89),
`cargo-clippy`, `rustfmt`, `pkg-config`, `libssl-dev`, `clang`, `procps`, `util-linux`,
`sudo` and `gosu`.

```bash
./scripts/docker-start.sh     # build the image if needed, start the container
./scripts/docker-shell.sh     # enter as the unprivileged `only` user
./scripts/docker-stop.sh      # stop and remove the container (keeps Cargo volumes)
```

`docker-start.sh --build` forces a rebuild; `docker-stop.sh --purge` also removes the
`cargo-registry`/`cargo-git`/`cargo-target` volumes. The container runs with the
unprivileged user **`only`** (uid/gid 1000, matching the host desktop user) and password
**`1`** for `sudo`; the entrypoint prepares the PM-QoS device and the root-owned Cargo
volumes once, then drops privileges. One-off commands also run as `only`:

```bash
docker compose run --rm sim bash
```

`./scripts/docker-shell.sh --root` enters as root when needed.

Inside the container:

```bash
cargo test --workspace
cargo build --release --workspace
./scripts/verify_v01.sh        # 30 s RSS + 12 s latency baseline
./scripts/rt_latency.sh        # SCHED_FIFO 80 + PM-QoS real-time latency test
```

The container is configured with:

- `shm_size: 2gb` — enough for the 15 MiB image service and 24k-point clouds;
- `cap_add: SYS_NICE`, `ulimits.rtprio: 99`, `ulimits.memlock: -1`;
- `/dev/cpu_dma_latency` passed through for C-state PM-QoS control;
- named volumes for `cargo-registry`, `cargo-git` and `target` (no repeated downloads, no
  root-owned build artifacts in the host tree).

> If Docker Hub / apt / rustup are only reachable through a local HTTP proxy, the compose
> build forwards `HTTP_PROXY`, `HTTPS_PROXY`, `ALL_PROXY` and `NO_PROXY` from the host.

## Real-time latency validation

The standard `verify_v01.sh` intentionally uses the default scheduler. On the development
desktop it passes 5 of 6 acceptance groups; only the IMU P99 red line is missed:

| Run | IMU P50 | IMU P99 | IMU Max | Image P50 | Image P99 | Image Max |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: |
| `verify_v01.sh` baseline | 38.5 µs | 152.1 µs | 7312.9 µs* | 30.4 µs | 147.9 µs | 160.0 µs |
| `rt_latency.sh` (RT + PM QoS) | **12.2 µs** | **27.1 µs** | **90.7 µs** | **10.6 µs** | **22.3 µs** | **64.1 µs** |

\* Baseline Max includes process startup; the P99 is the relevant red-line metric.

`rt_latency.sh` runs `algo_sim` and `sensor_sim` with:

```bash
chrt -f 80 taskset -c 16 ./target/release/sensor_sim
chrt -f 80 taskset -c 20 ./target/release/algo_sim
```

and pins deepest CPU idle state to C0 via `/dev/cpu_dma_latency` for the duration of the
test. With SCHED_FIFO but without PM QoS, IMU P99 remained around 133–136 µs on this
desktop: real-time scheduling alone does not remove C-state wake-up tails. The PM-QoS
device plus dedicated physical cores brings P99 comfortably under the 100 µs requirement.

Measurements were taken in the v0.3 container on an Intel i7-14700 host with 2 GiB
`/dev/shm`; absolute numbers depend on the host and its background load.

## Launching nodes

### Simulated sensor + three algorithm nodes

```bash
talos launch config/launch.toml
```

This starts `sensor_sim` plus `algo_sim_1..3`, with colored `[node]` prefixes, multiplexed
stdout/stderr, and SIGTERM shutdown on Ctrl+C.

### Livox bag playback + Rerun visualization

Place the data archives under `data/` (git-ignored), extract the Livox ROS 1 bags, then:

```bash
talos launch config/launch_bag.toml
```

This starts `bag_player` (looping the first Livox bag) and `talos_viz`. `talos_viz` opens a
Rerun Viewer by default; use `--rrd <path>` for headless recordings:

```bash
talos_viz --rrd /tmp/talos.rrd --img-scale 0.5
```

If the Viewer cannot be started, `talos_viz` falls back to `talos_viz_fallback.rrd`.

Install a matching Viewer (0.28.2) with:

```bash
pipx install rerun-sdk==0.28.2
# or
cargo install rerun-cli --version 0.28.2 --locked
```

### M2DGR bag playback

The M2DGR sequences (Velodyne + JPEG cameras) use different topic names and payload sizes.
`bag_player` accepts source-topic overrides and selects the Talos payload type from the
first frame:

```bash
./target/release/bag_player --bag data/m2dgr/door_02.bag \
  --imu-topic /camera/imu \
  --image-topic /camera/color/image_raw/compressed \
  --cloud-topic /velodyne_points
```

- `/camera/imu` (191 Hz) -> `/sensor/imu` (`ImuMsg`)
- 640x480 JPEG `CompressedImage` -> `/sensor/cam_front` (`Image640x480`)
- `/velodyne_points` (~49k points, 10 Hz) -> `/sensor/lidar` (`PointCloud64k`)

`talos hz` and `talos_viz` auto-detect `Image640x480` and `PointCloud64k`, so the same
`talos list` / `talos hz` / `talos_viz --rrd` workflow works without extra flags.

### Perception loop (v0.4)

`lidar_perception` subscribes to `/sensor/lidar`, crops the ROI, fits a RANSAC ground
plane, clusters non-ground points on a 0.25 m BEV grid and publishes:

- `/perception/obstacles` (`PointCloud64k`) — non-ground obstacle points;
- `/perception/bboxes` (`BBox3DArray128`) — axis-aligned 3D boxes with the input frame
  timestamp preserved for end-to-end latency measurements.

One command starts the full bag -> perception -> Rerun loop:

```bash
talos launch config/launch_m2dgr_perception.toml
```

The node prints per-second `avg_ms`, obstacle-point and box counts, and a global
mean/P50/P99 summary when it stops. `talos hz /perception/obstacles` and
`talos hz /perception/bboxes` work without a `--type` flag.

### Tracking loop (v0.5a)

`lidar_tracker` consumes `/perception/bboxes` and adds a constant-velocity Kalman filter
(state `[x,y,z,vx,vy,vz]`, 3D centre measurement, dt from the message timestamps clamped to
10-500 ms), Hungarian data association on BEV centre distance with a 2 m gate, and
`min_hits = 3` / `max_age = 5` track lifecycle management. Confirmed tracks are published
on `/perception/tracks` (`TrackedObjectArray128`) with the input frame timestamp, and
`track_id` is globally monotonic.

```bash
talos launch config/launch_m2dgr_mot.toml
```

`talos hz /perception/tracks` auto-detects the new payload. `talos_viz` renders tracked
boxes (colour hashed by id, `ID:<id> <speed>m/s` labels), velocity arrows (targets slower
than 0.2 m/s are skipped) and the last 30 centres per track as trajectory lines.

### Vision detection loop (v0.5b)

`vision_detector` subscribes to `/sensor/cam_front` (both image payload types), letterboxes
the frame to 640x640, runs YOLOv8n inference through ONNX Runtime and publishes per-class
NMS-filtered boxes on `/perception/bboxes_2d` (`BBox2DArray128`, original pixel coordinates,
input timestamp preserved).

```bash
./scripts/fetch_vision_assets.sh          # YOLOv8n + CPU ONNX Runtime
./scripts/fetch_vision_assets.sh --gpu    # + RF-DETR CUDA 13 / cuDNN 9 / ORT GPU
talos launch config/launch_m2dgr_vision.toml
```

The model is the COCO YOLOv8n export with a `[1, 3, 640, 640]` input and `[1, 84, 8400]`
output (normalised box coordinates are converted back to input pixels before the letterbox
inverse). `--conf` defaults to 0.35 and `--iou` to 0.45; on the first 20 s of the M2DGR
`door_02` sequence the COCO scores are low, so the demo uses `--conf 0.10`.

ONNX Runtime is loaded dynamically from `data/onnxruntime/lib/libonnxruntime.so`
(`ORT_DYLIB_PATH` is set in `docker-compose.yml`). This is a prebuilt C++ runtime shipped
with the node; `talos-core`, `talos-msgs`, `lidar_perception` and `lidar_tracker` remain
100% Rust. `talos_viz` overlays the boxes on `camera/front/bboxes_2d`, scaling the pixel
coordinates by `--img-scale` and labelling them with COCO class names and scores.

### Inspection commands

```bash
talos list                         # active iceoryx2 services
talos list --all                   # include internal talos-notify/* event services
talos hz /sensor/imu               # auto-detect payload type
talos hz /sensor/cam_front         # Image640x480 / Image2448x2048 (auto)
talos hz /sensor/lidar             # PointCloud24k / PointCloud64k (auto)
talos hz /perception/obstacles     # PointCloud64k (auto)
talos hz /perception/bboxes        # BBox3DArray128 (auto)
talos hz /perception/tracks        # TrackedObjectArray128 (auto)
talos hz /perception/bboxes_2d     # BBox2DArray128 (auto)
talos hz /cmd/vel --type twist
```

## Sensor data

The v0.2 Livox replay uses the real ROS 1 data in `data/extracted/livox_ros1`:

| Topic | Message | Rate | Notes |
| :--- | :--- | ---: | :--- |
| `/livox/imu` | `sensor_msgs/Imu` | ~170 Hz average (200 Hz active) | 5 ms `Header.stamp` cadence with gaps |
| `/image` | `sensor_msgs/Image` | ~2.07 Hz | 2448×2048 bgr8, 15,040,512 B/frame |
| `/livox/points` | `sensor_msgs/PointCloud2` | ~10 Hz | 24,000 points max, 22 B/point |

`bag_player` anchors each topic at its first bag-record position and uses the sensor
`Header.stamp` deltas for cadence; raw bag record timestamps for IMU are compressed into
write bursts and do not reflect the real 200 Hz stream. Published Talos frames carry a fresh
`CLOCK_MONOTONIC` timestamp.

## Tests

The workspace currently has 60 tests:

```bash
cargo test --workspace
cargo clippy --workspace --all-targets -- -D warnings
cargo fmt --all -- --check
```

- `talos-msgs`: C layout, size/offset and `ZeroCopySend`/`IceoryxSend` bounds for all
  messages, including the 15 MiB image, 24k/64k-point clouds, the 3D box batch and the
  tracked-object batch.
- `lidar_perception`: RANSAC plane recovery, ROI/ego filters, BEV cluster connectivity and
  percentile helpers.
- `lidar_tracker`: Kalman velocity convergence, 3x3 inversion, Hungarian nearest/gated
  association, track confirmation/deletion and monotonic ids.
- `vision_detector`: IoU, per-class NMS and letterbox coordinate restoration.
- `talos-core`: single-process QoS/timer/loan paths and cross-process SIGINT/SIGTERM +
  `/dev/shm` cleanup.
- Examples: timer/CLI/statistics helpers.
- Integration: `scripts/verify_v01.sh` covers the six SPEC acceptance groups; `scripts/rt_latency.sh`
  covers the real-time latency run.

## License

MIT — see [LICENSE](LICENSE).
