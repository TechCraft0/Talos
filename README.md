# Talos

**Talos** is a lightweight, real-time, zero-copy robot runtime for resource-constrained
ARM64 edge boards (RK3588, Jetson Orin Nano). It targets the single-board, multi-process
communication and control plane that is usually hidden under ROS 2 + DDS, while keeping the
framework itself small enough to reason about and audit.

> **Status: v0.1 architecture rewrite, Phase 4 (L3/L4) functionally complete.**
> The zero-allocation gate is accounted for Talos-side code; iceoryx2 0.10.1's per-loan
> chunk handle allocation is documented below. `Bypass` uses the accepted
> "receive → loan → single memcpy → send" pass-through for v0.1.
> The previous v0.3 prototype is preserved by the `v0.3.0` git tag; this branch intentionally
> starts from a clean L0 contract and rebuilds the runtime in the Phase 2–5 order.

The full architecture, red lines, acceptance thresholds and roadmap are in
[docs/ARCHITECTURE_V0_1.md](docs/ARCHITECTURE_V0_1.md).

## Phase 1–4 deliverables

| Crate | Responsibility | Runtime dependencies |
| :--- | :--- | :--- |
| `talos-abi` | 64-byte `MsgHeader`, error codes, node states, control commands, hardware buffer descriptors | **none** |
| `talos-msgs` | Standard fixed and dynamic message contracts (`Imu`, `Odometry`, `Detection2DArray`, `Image`, `PointCloud`, `Tensor`) | `talos-abi` only |
| `talos-core` | iceoryx2 transport, WaitSet executor, four-state lifecycle, wiring, control plane, telemetry and type-agnostic byte transport | `talos-abi`, `iceoryx2`, `libc`, `thiserror` |
| `talos-cli` | Single `talos` binary: supervisor + type-agnostic diagnostics + MCAP record/play | `talos-abi`, `talos-core`, `iceoryx2`, `clap`, `serde`/`toml`, `mcap`, `libc` |
| `talos-ffi` | Pure C99 ABI (`libtalos_ffi.so`/`.a` + `talos.h`), header-only C++20 `talos.hpp`, Python `ctypes`/`memoryview` binding | `talos-abi`, `talos-core`, `libc`, `thiserror` |
| `talos-bridge` | Isolated bypass process: whitelisted sampling, CPU JPEG scaling, Foxglove WebSocket | `talos-abi`, `talos-core`, `talos-msgs`, `tokio`, `tokio-tungstenite`, `serde_json`, `base64`, `jpeg-encoder` |
| `talos-example-minimal` | 40-line Rust node template | `talos-core`, `talos-msgs` |

Only `talos-bridge` links `tokio`, a network stack and an image codec; it runs as a separate
process and adds zero cost when it is not started.

Both L0 crates are `no_std` compatible (the unit-test harness uses std). `cbindgen` is a
build-dependency only; it generates:

- `crates/talos-abi/include/talos_abi.h`
- `crates/talos-msgs/include/talos_msgs.h`
- `crates/talos-ffi/include/talos.h`

`crates/talos-ffi/include/talos.hpp` is the hand-written, header-only C++20 RAII wrapper.

### Memory contract

Track A (fixed messages) is `#[repr(C, align(64))]` and begins with a 64-byte `MsgHeader`.
Track B (dynamic image/point-cloud/tensor payloads) uses:

```text
0..64      MsgHeader     64 B
64..128    MetaHeader    64 B, concrete type such as talos_msgs::Image
128..128+N payload       N B, 64-B aligned
```

The 64-byte metadata block (`Image`, `PointCloud`, `Tensor`) carries explicit
dimensions/stride/format and reserves the DMA-BUF/NVMM fields for later evolution; no
resolution or sensor-specific name is hardcoded in the message crate. The concrete metadata
type is identified by `MsgHeader::type_hash`, so the same bytes are interpreted identically
by Rust, C and C++ consumers.

### Type hashes

`talos_abi::type_hash` is a const FNV-1a 64-bit hash over a stable type name. Every concrete
message implements `TypeHash` and either `FixedMsg` or `DynamicMsg`; the runtime (Phase 2)
writes that hash into `MsgHeader::type_hash` and validates both endpoints before connecting.

## Build and verify

```bash
cargo check --workspace --all-targets
cargo clippy --workspace --all-targets -- -D warnings
cargo test --workspace
./scripts/check_headers.sh
```

`check_headers.sh` builds the C headers and compiles the L0 layout assertions plus
[`crates/talos-ffi/tests/c_header_layout.c`](crates/talos-ffi/tests/c_header_layout.c) and
[`crates/talos-ffi/tests/cpp_header_layout.cpp`](crates/talos-ffi/tests/cpp_header_layout.cpp)
with `-Wall -Wextra -Werror` as both C11 and C++20. It covers `talos_abi.h`, `talos_msgs.h`,
`talos.h` and `talos.hpp`.

Expected test count after Phase 4: **23 tests** (8 ABI + 5 message-layout + 5 core/runtime
+ 3 CLI gate tests + 1 cross-language FFI + 1 bridge isolation).

## Talos CLI (L2)

`cargo build -p talos-cli` produces a single static `talos` binary. It never links
`talos-msgs`: `list`, `hz`, `top`, `ctl`, `record` and `play` introspect each topic through
`talos-abi::MsgHeader` plus the iceoryx2 `AttributeSet` and static type details, using the
gateway markers (`CustomPayloadMarker` / `CustomHeaderMarker`).

```bash
talos up profile.toml [--only cam,det]     # supervisor with PGID + PR_SET_PDEATHSIG
talos list                                  # topics, type names/hashes, payload specs, pub/sub counts
talos hz /cam_front/image --latency         # header-only rate/drop/P50/P99 IPC latency
talos top                                   # 1 Hz telemetry: state, WaitSet cycle, RSS
talos ctl detector pause                    # pause | resume | bypass | set k=v
talos record --topic /cam_front/image --output run.mcap --duration 10
talos play run.mcap --rate 1
```

`topology.toml` declares nodes; `profile.toml` selects a subset and binds deployment details:

```toml
# topology.toml
[[node]]
name = "camera"
command = ["/opt/talos/bin/camera"]
restart = "on-failure"      # never | on-failure | always
backoff_ms = 100
max_backoff_ms = 5000

[node.env]
LOG_LEVEL = "info"

[node.remap]
image_in = "/cam_front/image"

[node.params]
exposure = 1.5

# profile.toml
topology = "topology.toml"
only = ["camera", "detector"]

[defaults]
cpus = "0-3"                # also accepts "0,2-3" or "0xF"
priority = 10

[[node]]
name = "detector"
cpus = "2-3"
priority = 20
```

The supervisor injects `TALOS_REMAP_*`, `TALOS_PARAM_*`, `TALOS_CPU_MASK` and
`TALOS_PRIORITY` into each child, reclaims unreferenced `iox2_*` segments from `/dev/shm`
before start and after exit, and restarts failed nodes with capped exponential backoff.
`talos record` writes raw `MsgHeader` + shared-memory slices into a standard, uncompressed
MCAP container; `talos play` rebuilds the service type from channel metadata and replays
samples at their original timestamp cadence.

## C / C++ / Python FFI (L3)

`cargo build -p talos-ffi` produces `libtalos_ffi.so`, `libtalos_ffi.a` and `talos.h`.
Opaque handles (`TalosNode`, `TalosPub`, `TalosSub`, `TalosSample`) plus plain `int32_t`
status codes cross the boundary; no Rust-only type is exposed and payloads are never copied:

- `talos_pub_loan_bytes` → writable shared-memory pointer (header stamped at 0, 64-byte
  metadata at 64, payload at 128) and `talos_pub_commit`.
- `talos_sub_take` → read-only `TalosMsgHeader` + payload pointers, then
  `talos_sample_release`.
- `talos_node_state`, `talos_node_set_param_*`, `talos_node_get_param_*`,
  `talos_node_resolve_topic`.

Each node starts a background thread that serves `/_talos/ctl/<node>` and the 1 Hz telemetry
heartbeat, so external nodes inherit remapping, parameters and the control plane.

```bash
cargo build -p talos-ffi
c++ -std=c++20 -I crates/talos-ffi/include -I crates/talos-msgs/include \
    -I crates/talos-abi/include crates/talos-ffi/examples/cpp_pubsub.cpp \
    -L target/debug -ltalos_ffi -lpthread -ldl -lm -o /tmp/cpp_pubsub
LD_LIBRARY_PATH=target/debug /tmp/cpp_pubsub pub
PYTHONPATH=crates/talos-ffi/python TALOS_FFI_LIB=$PWD/target/debug/libtalos_ffi.so \
    python3 crates/talos-ffi/examples/python_pubsub.py sub
```

The `cross_language` integration test compiles the C++ example and runs both directions
(C++ → Python and Python → C++), validating a 1920×1080 BGR image (6,220,800 payload bytes)
without any transport copy.

## Bypass bridge (L4)

```bash
cargo run -p talos-bridge -- --topics /cam_front/image,/det_out --fps 5
# open ws://127.0.0.1:8765 in Foxglove Studio
```

The bridge is a separate process and the only crate that links `tokio`, a network stack and
an image codec. It attaches with `Qos::Sensor` (latest sample wins) and decimates to the
requested fps. `FrameEncoder` hides the codec; v0.1 ships a CPU nearest-neighbour downscale
plus JPEG and reserves the Rockchip MPP / Jetson NVJPEG slot. `MsgHeader::type_hash` selects
the Foxglove schema: `CompressedImage` (images/JPEG and pre-compressed payloads),
`PointCloud`, `PoseInFrame` (odometry) and `ImageAnnotations` (detections). All clients share
a bounded broadcast ring: a stalled or disconnected PC lags and drops frames instead of
backpressuring publishers.

### Phase 2 known limitation

iceoryx2 0.10.1 allocates one `Rc` chunk handle in `SampleMutUninit::new` for every
`loan_uninit` / `loan_slice_uninit`; this is inside the upstream port API and cannot be
disabled by Talos. The zero-allocation integration test therefore accounts for exactly one
such handle per published sample and asserts that **Talos code adds zero allocations**:

```text
10,000 fixed+dynamic frames, 20,000 published samples
tracked allocations == 20,000 iceoryx2 chunk handles
Talos-side extra allocations == 0
```

`talos_core::executor::Executor::poll` (receive, callbacks, state transitions, parameter table,
percentile calculation) is allocation-free after warm-up. The `WaitSet` wait call itself also
allocates a small `Vec` internally in iceoryx2 0.10.1; the executor's busy fast path avoids it
while data is pending. v0.1 deliberately does not fork iceoryx2 for this upstream limitation.

## Roadmap

- **Phase 1 (done)** — L0 `talos-abi` + `talos-msgs`, C headers and layout gates.
- **Phase 2 (done)** — L1 `talos-core`: WaitSet executor, QoS, four-state
  machine, remapping, control plane and allocation accounting tests.
- **Phase 3 (done)** — L2 `talos-cli`: supervisor, process-group cascade,
  `/dev/shm` reclamation, type-agnostic diagnostics and MCAP record/play.
- **Phase 4 (done)** — L3 `talos-ffi` (C99 ABI, C++20 `talos.hpp`, Python zero-copy binding)
  and L4 `talos-bridge` (whitelisted sampling, CPU JPEG, Foxglove WebSocket).
- **Phase 5** — `talos-bench` and ARM64 acceptance reports.

## License

MIT — see [LICENSE](LICENSE).
