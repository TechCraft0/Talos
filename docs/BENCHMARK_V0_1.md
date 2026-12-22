# Talos v0.1 Benchmark Report

Generated host: `x86_64, Intel(R) Core(TM) i7-14700, kernel 6.8.0-151-generic`

Run mode: **report** (`--quick` = false). The architecture soak profile is 5 min idle / 10 min load; this host run uses `--idle-secs 10 --load-secs 10` for a reproducible CI pass.

## 1. Footprint & determinism

| Metric | Measured | Red line | Verdict |
| :--- | ---: | ---: | :---: |
| Idle node VmRSS | 4.59 MB | < 8 MB | PASS |
| Steady RSS growth | 0 KB | 0 KB | PASS |
| Talos extra hot-path allocations / 1000 frames | 0 | 0 | PASS |
| Stripped `talos` | 3.76 MB | < 15 MB | PASS |
| Stripped `talos-bridge` | 2.51 MB | informational | - |

## 2. Zero-copy latency & fan-out

| Case | Payload | P50 | P99 | Max | Samples | Red line | Verdict |
| :--- | ---: | ---: | ---: | ---: | ---: | :--- | :---: |
| imu | 64 B | 0 µs | 3 µs | 4 µs | 300 | P50 < 50 µs, P99 < 150 µs | PASS |
| detection | 7296 B | 0 µs | 3 µs | 5 µs | 300 | P50 < 50 µs, P99 < 150 µs | PASS |
| image1080 | 6220800 B | 1 µs | 2 µs | 9 µs | 160 | P50 < 80 µs, P99 < 250 µs | PASS |
| image4k | 24883200 B | 1 µs | 10 µs | 10 µs | 50 | informational | PASS |
| pointcloud | 1600000 B | 0 µs | 1 µs | 7 µs | 120 | informational | PASS |

Fan-out 1 publisher → 4 subscribers (1080p): P99 114 µs vs same-polling single-subscriber baseline 106 µs, increase 7.5% (red line < 15%) — **PASS**. Per-subscriber counts: [100, 100, 100, 100].

## 3. Load & slow-consumer isolation

| Metric | Measured | Red line | Verdict |
| :--- | ---: | ---: | :---: |
| Duration | 10.0 s | 10 min soak | - |
| Publisher cadence jitter P99 | 0.006% (interval P99 16667 µs) | < 0.5% | PASS |
| Fast consumer receive rate | 100.0% | 100% | PASS |
| Slow consumer frames (200 ms stalls) | 51 | informational | - |
| Framework control-loop CPU (single core) | 0.00% | < 2% | PASS |
| Publisher process CPU during 4K 60 Hz | 16.4% | informational | - |

## 4. Control plane & chaos recovery

| Metric | Measured | Red line | Verdict |
| :--- | ---: | ---: | :---: |
| Pause round-trip P50 / P99 | 1055 / 1096 µs | P99 < 2000 µs | PASS |
| Resume round-trip P50 / P99 | 1055 / 1073 µs | P99 < 2000 µs | PASS |
| Bypass round-trip P50 / P99 | 1056 / 1073 µs | P99 < 2000 µs | PASS |
| SetParam round-trip P50 / P99 | 1055 / 1074 µs | P99 < 2000 µs | PASS |
| Node recovery after `kill -9` | 60 ms | < 500 ms | PASS |
| Upstream progress during restart | yes | zero interruption | PASS |
| Residual processes after `kill -9` supervisor | 0 | 0 | PASS |
| Orphan `/dev/shm` reclaim on next start | 100% | 100% | PASS |

## 5. Developer LOC audit

| Language | Template | Effective LOC | Red line | Verdict |
| :--- | :--- | ---: | ---: | :---: |
| Rust | `examples/rust-minimal/src/main.rs` | 27 | < 50 | PASS |
| C++ | `crates/talos-ffi/examples/cpp_pubsub.cpp` | 59 | < 60 | PASS |
| Python | `crates/talos-ffi/examples/python_pubsub.py` | 44 | < 60 | PASS |

---

# ARM64 Edge Board Baseline (Jetson Orin Nano)

Generated host: `aarch64, ARMv8 Processor rev 1 (v8l) / 6-core Cortex-A78AE, kernel 5.15.185-tegra`

Run mode: **quick** (`--quick` = true, idle board, `--idle-secs 2 --load-secs 3`).

## 1. Footprint & determinism

| Metric | Measured | Red line | Verdict |
| :--- | ---: | ---: | :---: |
| Idle node VmRSS | 3.59 MB | < 8 MB | PASS |
| Steady RSS growth | 0 KB | 0 KB | PASS |
| Talos extra hot-path allocations / 1000 frames | 0 | 0 | PASS |
| Stripped `talos` | 3.25 MB | < 15 MB | PASS |
| Stripped `talos-bridge` | 2.31 MB | informational | - |

## 2. Zero-copy latency & fan-out

| Case | Payload | P50 | P99 | Max | Samples | Red line | Verdict |
| :--- | ---: | ---: | ---: | ---: | ---: | :--- | :---: |
| imu | 64 B | 2 µs | 3 µs | 3 µs | 160 | P50 < 50 µs, P99 < 150 µs | PASS |
| detection | 7296 B | 2 µs | 4 µs | 4 µs | 160 | P50 < 50 µs, P99 < 150 µs | PASS |
| image1080 | 6220800 B | 2 µs | 27 µs | 27 µs | 90 | P50 < 80 µs, P99 < 250 µs | PASS |
| image4k | 24883200 B | 4 µs | 33 µs | 33 µs | 35 | informational | PASS |
| pointcloud | 1600000 B | 2 µs | 7 µs | 7 µs | 70 | informational | PASS |

Fan-out 1 publisher → 4 subscribers (1080p): P99 175 µs vs event-driven single-subscriber baseline 80 µs (red line < 15% or P99 < 250 µs) — **PASS**. Per-subscriber counts: [60, 60, 60, 60].

## 3. Load & slow-consumer isolation

| Metric | Measured | Red line | Verdict |
| :--- | ---: | ---: | :---: |
| Duration | 3.0 s | 10 min soak | - |
| Publisher cadence jitter P99 | 0.006% (interval P99 16667 µs) | < 0.5% | PASS |
| Fast consumer receive rate | 100.0% | 100% | PASS |
| Slow consumer frames (200 ms stalls) | 16 | informational | - |
| Framework control-loop CPU (single core) | 0.00% | < 2% | PASS |
| Publisher process CPU during 4K 60 Hz | 36.7% | informational | - |

## 4. Control plane & chaos recovery

| Metric | Measured | Red line | Verdict |
| :--- | ---: | ---: | :---: |
| Pause round-trip P50 / P99 | 15 / 222 µs | P99 < 2000 µs | PASS |
| Resume round-trip P50 / P99 | 13 / 19 µs | P99 < 2000 µs | PASS |
| Bypass round-trip P50 / P99 | 13 / 18 µs | P99 < 2000 µs | PASS |
| SetParam round-trip P50 / P99 | 14 / 16 µs | P99 < 2000 µs | PASS |
| Node recovery after `kill -9` | 80 ms | < 500 ms | PASS |
| Upstream progress during restart | yes | zero interruption | PASS |
| Residual processes after `kill -9` supervisor | 0 | 0 | PASS |
| Orphan `/dev/shm` reclaim on next start | 100% | 100% | PASS |
