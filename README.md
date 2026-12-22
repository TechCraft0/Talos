# Talos

<p align="center">
  <img src="assets/header.svg" alt="Talos — Zero-Copy Edge Robotics & Autonomous Driving Runtime" width="100%">
</p>

<p align="center">
  <a href="https://github.com/TechCraft0/Talos/releases/tag/v0.1.1"><img alt="Release v0.1.1" src="https://img.shields.io/badge/release-v0.1.1-F74C00?style=flat-square"></a>
  <img alt="License MIT" src="https://img.shields.io/badge/license-MIT-0F172A?style=flat-square">
  <img alt="Rust 2021" src="https://img.shields.io/badge/rust-2021-FF7A33?style=flat-square">
  <img alt="Platform x86_64 / ARM64" src="https://img.shields.io/badge/platform-x86__64%20%2F%20ARM64-00D4FF?style=flat-square">
</p>

<p align="center">
  <b>English</b> | <a href="README_ZH.md">简体中文</a>
</p>

**Talos** is a lightweight, real-time, zero-copy robotics runtime for resource-constrained ARM64 edge
boards (RK3588, Jetson Orin Nano). It focuses on exactly one job: keeping single-board multi-process
shared-memory communication, lifecycle orchestration and the observable control plane as thin as
possible, replacing the heft of ROS 2 + DDS on high-rate perception, on-device inference and
real-time control paths.

## Why Talos

The design reduces to four words: **lightweight, fast, minimal footprint, fully replaceable**.

- **Lightweight** — the core ships only communication, state machines, orchestration and diagnostics
  primitives. No business algorithms, no sensor bindings, no GUI on the board.
- **Fast** — zero-copy shared memory: 1080p one-way latency from publisher `commit` to a
  subscriber's zero-copy view is **P50 1–2 µs / P99 2–27 µs** across x86_64 and Jetson Orin Nano,
  with event-driven control-plane round trips at **P50 13–16 µs**.
- **Minimal footprint** — an idle pure-Rust node holds **3.59 MB** steady-state `VmRSS` on Jetson
  Orin Nano (**4.59 MB** on x86_64), the stripped `talos` binary is **3.25–3.76 MB**, and Talos adds
  **0** hot-path heap allocations.
- **Fully replaceable** — a single static binary covers topology launch, type-driven diagnostics,
  Zstd-compressed self-contained MCAP record/play and Foxglove WebSocket v1 bypass streaming,
  covering the common single-board ROS 2 + DDS paths.

Talos targets the **real-time data plane inside one compute board**: cameras, IMU, point clouds,
detection boxes and control commands flow between processes through zero-copy shared memory, while
lifecycle, parameters, state and diagnostics are handled by one control plane. The repository keeps
only minimal multi-language templates and a synthetic benchmark suite; real algorithms and desktop
tooling live in external repositories.

### Four architecture red lines

1. **Strict one-way dependencies (DAG)** — lower layers never see upper layers; `talos-core` and
   `talos-cli` have zero business-message dependencies, and `talos-msgs` depends only on `talos-abi`.
2. **Zero extra hot-path allocation** — after a node enters `Running`, Talos-side extra
   `alloc_count` must be `0`. The only exception is iceoryx2 0.10.1's fixed per-loan chunk handle `Rc`.
3. **Zero `tokio`, zero network in the core** — cross-machine transport, image encoding and remote
   visualization are isolated in the separate `talos-bridge` process; the core has no `tokio`, no
   network stack and no `toml`/`serde` parsing.
4. **Zero backpressure from bypass observation** — every diagnostic and visualization attaches as a
   `Qos::Sensor` slow consumer; a stalled, disconnected or crashed PC never backpressures the sensor
   or control paths.

## Architecture

```text
L3/L4   talos-ffi (C99 / C++20 / Python)        talos-bridge (Foxglove WS v1 + JPEG)
                     |                                        ^
                     v                                        |
L2      talos-cli   supervisor, list / hz / top / ctl, MCAP record (--compress zstd) / play (mmap)
                     |
L1      talos-core  iceoryx2 transport, WaitSet executor, four-state lifecycle,
                     wiring / remap, event-driven control plane, telemetry, byte transport
                     |
L0      talos-abi   64-B MsgHeader, errors, node states, control commands
        talos-msgs  Imu, Odometry, Detection2DArray, Twist, ControlCmd,
                     Image, CompressedImage, PointCloud, Tensor, PayloadCodec
                     |
        ============ shared memory (/dev/shm, iceoryx2 zero-copy ports) ============

talos-bench sits above every layer: it is an evaluation binary that depends on L0–L4
and never leaks back into the runtime libraries.
```

| Layer | Crate | Responsibility | Runtime dependencies |
| :--- | :--- | :--- | :--- |
| **L0 contract** | `talos-abi` | 64-byte `MsgHeader`, error codes, node states, control commands, hardware buffer descriptors | **none** (`no_std` compatible) |
| **L0 messages** | `talos-msgs` | `Imu`, `Odometry`, `Detection2DArray`, `Twist`, `ControlCmd`, `Image`, `CompressedImage`, `PointCloud`, `Tensor`, `PayloadCodec` | `talos-abi` |
| **L1 runtime** | `talos-core` | iceoryx2 zero-copy transport, single-thread `WaitSet`, four-state lifecycle, remapping, event-driven control plane, 1 Hz telemetry, type-agnostic byte views | `talos-abi`, `iceoryx2`, `libc`, `thiserror` |
| **L2 orchestration** | `talos-cli` | Single `talos` binary: supervisor, type-driven diagnostics, Zstd MCAP record/attach & `mmap` play | `talos-abi`, `talos-core`, `clap`, `serde`/`toml`, `mcap` (`zstd`), `libc` |
| **L3 cross-language** | `talos-ffi` | C99 ABI (`libtalos_ffi.so`/`.a` + `talos.h`), header-only C++20 `talos.hpp`, Python `ctypes`/`memoryview` binding, fixed/dynamic topics, event-driven receive | `talos-abi`, `talos-core`, `libc`, `thiserror` |
| **L4 bypass bridge** | `talos-bridge` | Whitelisted sampling, CPU JPEG scaling, standard Foxglove WebSocket v1 (`serverInfo`/`advertise`/`subscribe`/`unsubscribe`); opt-in separate process | `talos-abi`, `talos-core`, `talos-msgs`, `tokio`, `tokio-tungstenite`, `serde_json`, `base64`, `jpeg-encoder` |
| **Top-level eval** | `talos-bench` | Synthetic benchmark: footprint, IPC latency/fan-out, load isolation, control-plane/chaos, LOC audit | `talos-abi`, `talos-msgs`, `talos-core`, `libc`, `anyhow` |
| **Minimal example** | `talos-example-minimal` | 27-effective-line Rust node template | `talos-core`, `talos-msgs` |

### Dual-track zero-copy memory model

Track A (fixed messages: `Imu`, `Odometry`, `Detection2DArray`, `Twist`, `ControlCmd`) is
`#[repr(C, align(64))]` with `MsgHeader` as the first field; Track B (`Image`, `CompressedImage`,
`PointCloud`, `Tensor`) requests one contiguous shared-memory block through `loan_slice_uninit`:

```text
0   .. 64      MsgHeader    64 B, magic / type_hash / seq / timestamp_ns / payload_len
64  .. 128     MetaHeader   64 B, e.g. Image width / height / stride / pixel_format or CompressedImage codec
128 .. 128+N   Payload      raw or codec-encoded bytes, naturally 64-byte aligned, wrappable as a zero-copy view
```

The concrete metadata type is identified by `MsgHeader::type_hash` (FNV-1a 64), so Rust, C, C++ and
Python interpret the same bytes identically. v0.1 fixes `mem_backend = ShmInline` and reserves the
`DmaBuf`/`NVMM` descriptor slots in the ABI.

## Measured baselines (x86_64 & ARM64 Jetson Orin Nano)

All workloads are synthesised in memory via `talos-bench`; no dataset, bag/MCAP or model weights are
required.

| Dimension | x86_64 (Core i7-14700) | ARM64 (Jetson Orin Nano) | Red line | Verdict |
| :--- | :--- | :--- | :--- | :---: |
| Footprint | idle `VmRSS` **4.59 MB**; growth **0 KB**; `talos` **3.76 MB** | idle `VmRSS` **3.59 MB**; growth **0 KB**; `talos` **3.25 MB** | < 8 MB / = 0 / < 15 MB | PASS |
| Hot-path allocation | Talos extra allocations **0** | Talos extra allocations **0** | = 0 | PASS |
| IPC latency | `Imu` P99 **3 µs**; 1080p P99 **2 µs**; 4K P99 **10 µs** | `Imu` P99 **3 µs**; 1080p P99 **27 µs**; 4K P99 **33 µs** | small P99 < 150 µs; 1080p P99 < 250 µs | PASS |
| 1 → 4 fan-out (1080p) | P99 **114 µs** | P99 **175 µs** (event-driven) | < 15% or P99 < 250 µs | PASS |
| Load isolation (4K 60 Hz) | jitter **0.006%**; fast rate **100%**; ctrl CPU **0.00%** | jitter **0.006%**; fast rate **100%**; ctrl CPU **0.00%** | < 0.5% / 100% / < 2% | PASS |
| Control plane | Pause/Resume/Bypass/SetParam P99 **22–123 µs** (CI) | P50 **13–15 µs** / P99 **16–222 µs** | P99 < 2 ms | PASS |
| Chaos recovery | `kill -9` recovery **60 ms**; residual **0**; `/dev/shm` **100%** | `kill -9` recovery **80 ms**; residual **0**; `/dev/shm` **100%** | < 500 ms / = 0 / 100% | PASS |
| Integration friction | Rust **27**, C++ **59**, Python **44** LOC | Rust **27**, C++ **59**, Python **44** LOC | < 50 / < 60 / < 60 | PASS |

Full detail, topology and pass criteria live in [docs/BENCHMARK_V0_1.md](docs/BENCHMARK_V0_1.md);
the original red lines and acceptance rules are in [docs/ARCHITECTURE_V0_1.md](docs/ARCHITECTURE_V0_1.md).

## Quick start

### Requirements

- Linux (x86_64 dev box, or RK3588 / Jetson Orin Nano ARM64 boards)
- Rust stable (2021 edition, MSRV 1.89) and Cargo
- A working `/dev/shm` (iceoryx2 shared-memory ports depend on it; ≥ 1–2 GB recommended for 1080p/4K)
- Optional: a C/C++ toolchain (FFI examples) and Python 3 (Python binding)

### Build and gates

```bash
cargo build --release --workspace

# Single local gate (fmt + clippy -D warnings + workspace tests + C11/C++20 headers + quick bench)
./scripts/gate.sh
```

### End-to-end commands

```bash
# 1. Declarative launch (supervisor + PGID + PR_SET_PDEATHSIG)
./target/release/talos up profile.toml

# 2. Diagnostics: topics, rate, latency, resources
talos list
talos hz /cam_front/image --latency
talos top

# 3. Control plane: pause / resume / bypass / live parameter update
talos ctl detector pause
talos ctl detector resume
talos ctl detector bypass
talos ctl detector set exposure=2.0

# 4. Schema-free record (with optional Zstd chunk compression & config attachments) and mmap replay
talos record --topic /cam_front/image --compress zstd --attach profile.toml --output run.mcap --duration 10
talos play run.mcap --rate 1

# 5. Bypass visualization (Foxglove WebSocket v1): connect Foxglove Studio to ws://127.0.0.1:8765
./target/release/talos-bridge --topics /cam_front/image,/det_out --fps 5

# 6. Synthetic benchmark
cargo run --release -p talos-bench -- --quick    # fast CI smoke run
cargo run --release -p talos-bench -- --report   # full report written to docs/BENCHMARK_V0_1.md

# 7. Package standalone relocatable C/C++/Python SDK (with TalosConfig.cmake)
./scripts/package_sdk.sh                         # outputs dist/talos-sdk/
```

Use `./target/release/talos` if `talos` is not on `PATH`; `up` accepts `--only cam,det` to launch a
topology subset.

### Topology and profile example

```toml
# topology.toml: nodes, restart policy, env, remapping and initial parameters
[[node]]
name = "camera"
command = ["/opt/talos/bin/camera"]
restart = "on-failure"        # never | on-failure | always
backoff_ms = 100
max_backoff_ms = 5000

[node.env]
LOG_LEVEL = "info"

[node.remap]
image_in = "/cam_front/image"

[node.params]
exposure = 1.5

# profile.toml: select a subset and bind deployment details
topology = "topology.toml"
only = ["camera", "detector"]

[defaults]
cpus = "0-3"                  # also accepts "0,2-3" or "0xF"
priority = 10

[resources]
max_shm_mb = 64               # per-message shared-memory cap

[nodes.detector]
cpus = "2-3"
priority = 20
```

The supervisor injects `TALOS_REMAP_*`, `TALOS_PARAM_*`, `TALOS_CPU_MASK`, `TALOS_PRIORITY` and
`TALOS_MAX_*` into each child, reclaims unreferenced `iox2_*` shared-memory segments before start
and after exit, and restarts failed nodes with capped exponential backoff.

## Cross-language integration

The cross-language boundary never copies payloads: `talos_pub_loan_bytes` (dynamic) and
`talos_pub_loan_fixed` (fixed Track A) return writable shared-memory pointers, `talos_sub_take` /
`talos_sub_take_timeout` return read-only header and payload views with event-driven wakeup, and
`talos_sample_release` releases the sample. Python maps the same memory through `memoryview`.

| Language | Entry point | Effective LOC | Notes |
| :--- | :--- | ---: | :--- |
| Rust | [examples/rust-minimal/src/main.rs](examples/rust-minimal/src/main.rs) | 27 | Minimal publisher / subscriber node |
| C ABI | [crates/talos-ffi/include/talos.h](crates/talos-ffi/include/talos.h) | - | Opaque handles + `int32_t` status codes |
| C++20 | [crates/talos-ffi/examples/cpp_pubsub.cpp](crates/talos-ffi/examples/cpp_pubsub.cpp) | 59 | Header-only RAII wrapper `talos.hpp` |
| Python | [crates/talos-ffi/examples/python_pubsub.py](crates/talos-ffi/examples/python_pubsub.py) | 44 | `ctypes` + `memoryview`, zero copy |

```bash
# C++: build and run the publisher
cargo build -p talos-ffi
c++ -std=c++20 -I crates/talos-ffi/include -I crates/talos-msgs/include \
    -I crates/talos-abi/include crates/talos-ffi/examples/cpp_pubsub.cpp \
    -L target/debug -ltalos_ffi -lpthread -ldl -lm -o /tmp/cpp_pubsub
LD_LIBRARY_PATH=target/debug /tmp/cpp_pubsub pub

# Python: run the subscriber
PYTHONPATH=crates/talos-ffi/python TALOS_FFI_LIB=$PWD/target/debug/libtalos_ffi.so \
    python3 crates/talos-ffi/examples/python_pubsub.py sub
```

`cargo test -p talos-ffi --test cross_language` compiles the C++ example and runs both directions
(C++ → Python and Python → C++), exchanging a 1920×1080 BGR image (6,220,800 payload bytes) without a
transport copy.

### Hot-path zero-allocation accounting

iceoryx2 0.10.1 allocates one `Rc` chunk handle inside the upstream port API on every
`loan_uninit` / `loan_slice_uninit`, which Talos cannot disable. The zero-allocation test therefore
audits "total allocations == sample loans" and asserts that **Talos code adds zero allocations**.
`Executor::poll` (callbacks, state transitions, parameter table, percentile statistics) is
allocation-free after warm-up; v0.1 deliberately does not fork iceoryx2 for this upstream limitation.

## ARM64 cross-compilation and on-board validation

```bash
rustup target add aarch64-unknown-linux-gnu
sudo apt install gcc-aarch64-linux-gnu g++-aarch64-linux-gnu   # Debian / Ubuntu host

export CC_aarch64_unknown_linux_gnu=aarch64-linux-gnu-gcc
export CXX_aarch64_unknown_linux_gnu=aarch64-linux-gnu-g++
export AR_aarch64_unknown_linux_gnu=aarch64-linux-gnu-ar

./scripts/package_sdk.sh --target aarch64-unknown-linux-gnu --out dist/talos-sdk-arm64
```

Copy `dist/talos-sdk-arm64/` to the board (or build directly on-device), then rerun the acceptance:

```bash
./talos-bench --quick      # smoke-verify all red lines on-device
./talos-bench --report     # regenerate BENCHMARK_V0_1.md with board numbers
./talos list               # smoke-check shared-memory topics
```

Board CPU affinity and real-time priority are declared in `profile.toml` with no business-code
changes:

```toml
[defaults]
cpus = "0-3"        # little-core cluster; use "4-7" for the big cores
priority = 10

[nodes.detector]
cpus = "4-7"        # RK3588 / Orin Nano big cores
priority = 20
```

## References and acknowledgements

Talos builds on and takes design inspiration from the open-source projects below. Exact dependency
versions live in `Cargo.lock`, and every library keeps its upstream license.

### Direct dependencies

| Project | Version | License | Role in Talos |
| :--- | ---: | :--- | :--- |
| [iceoryx2](https://github.com/eclipse-iceoryx/iceoryx2) | 0.10.1 | MIT OR Apache-2.0 | L1 zero-copy shared-memory pub/sub and WaitSet foundation |
| [tokio](https://github.com/tokio-rs/tokio) | 1.x | MIT | Async runtime used only by L4 `talos-bridge` |
| [tokio-tungstenite](https://github.com/snapview/tokio-tungstenite) / [futures-util](https://github.com/rust-lang/futures-rs) | 0.21 / 0.3 | MIT / MIT OR Apache-2.0 | Foxglove WebSocket v1 server |
| [mcap](https://github.com/foxglove/mcap) | 0.26 | MIT | Schema-free record/replay container (with Zstd chunk compression) |
| [clap](https://github.com/clap-rs/clap) | 4.5 | MIT OR Apache-2.0 | `talos` CLI argument parsing |
| [serde](https://github.com/serde-rs/serde) / [toml](https://github.com/toml-rs/toml) / [serde_json](https://github.com/serde-rs/json) | 1.0 / 0.9 / 1.0 | MIT OR Apache-2.0 | Topology/profile config and Foxglove message serialization |
| [jpeg-encoder](https://github.com/vstroebel/jpeg-encoder) | 0.6 | (MIT OR Apache-2.0) AND IJG | Bridge CPU JPEG encoding |
| [base64](https://github.com/marshallpierce/rust-base64) | 0.22 | MIT OR Apache-2.0 | Foxglove binary message encoding |
| [libc](https://github.com/rust-lang/libc) / [thiserror](https://github.com/dtolnay/thiserror) / [anyhow](https://github.com/dtolnay/anyhow) | 0.2 / 2.0 / 1.0 | MIT OR Apache-2.0 | Syscalls, `mmap`, error types and error context |
| [cbindgen](https://github.com/mozilla/cbindgen) | 0.29 | MPL-2.0 | Build-time generation of `talos_abi.h` / `talos_msgs.h` / `talos.h` |

### Design references

| Project | What it informed |
| :--- | :--- |
| [ROS 2](https://github.com/ros2/ros2) / [DDS](https://www.dds-foundation.org/) | Topic, QoS, lifecycle and control-plane capability boundaries; Talos collapses these into single-board shared memory and one static binary |
| [Eclipse iceoryx](https://github.com/eclipse-iceoryx/iceoryx) | Memory-pool, pub/sub and service-discovery model for zero-copy shared-memory middleware |
| [Foxglove Studio](https://github.com/foxglove/studio) / [Foxglove WebSocket protocol](https://github.com/foxglove/ws-protocol) | Bypass visualization protocol (`foxglove.websocket.v1`), schema selection and browser-side rendering offload |
| [MCAP](https://mcap.dev/) | Self-describing message container with Zstd chunk compression and attachments used by `talos record` / `talos play` |
| [Spindle Lidar Codec](https://github.com/nightrome/spindle-lidar) | Self-contained recording metadata/calibration attachment pattern and error-bounded spinning LiDAR compression reference |
| [Rerun](https://github.com/rerun-io/rerun) | Optional v0.2+ remote `connect_grpc` visualization outlet |
| [Zenoh](https://github.com/eclipse-zenoh/zenoh) | v0.2+ multi-machine and UDP/gateway evolution reference |

## Documentation and roadmap

- [docs/ARCHITECTURE_V0_1.md](docs/ARCHITECTURE_V0_1.md): full architecture, four red lines,
  acceptance criteria and the v0.2+ evolution boundary
- [docs/FEATURE_MAP.md](docs/FEATURE_MAP.md): visible success signals and automated test coverage per command
- [docs/BENCHMARK_V0_1.md](docs/BENCHMARK_V0_1.md): x86_64 and ARM64 (Jetson Orin Nano) five-dimension benchmark results
- [README_ZH.md](README_ZH.md): Simplified Chinese documentation

| Phase | Status | Deliverable |
| :--- | :---: | :--- |
| Phase 1 | done | L0 `talos-abi` + `talos-msgs` (`Imu`, `Odometry`, `Detection2DArray`, `Twist`, `ControlCmd`, `Image`, `CompressedImage`, `PointCloud`, `Tensor`, `PayloadCodec`), C headers and layout gates |
| Phase 2 | done | L1 `talos-core`: WaitSet, four-state machine, remapping, event-driven control plane, zero-allocation audit |
| Phase 3 | done | L2 `talos-cli`: supervisor, process-group cascade, `/dev/shm` reclaim, Zstd MCAP record/attach & `mmap` play |
| Phase 4 | done | L3 `talos-ffi` (SDK packaging + CMake) and L4 `talos-bridge` (Foxglove WebSocket v1) |
| Phase 5 | in progress | `talos-bench` x86_64 + ARM64 Jetson Orin Nano baselines done; external node / CARLA co-simulation & soak validation next |

## License

MIT — see [LICENSE](LICENSE).
