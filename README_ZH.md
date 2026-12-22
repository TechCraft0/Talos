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
  <a href="README.md">English</a> | <b>简体中文</b>
</p>

**Talos** 是面向资源受限 ARM64 边缘板卡（RK3588、Jetson Orin Nano）的轻量实时零拷贝机器人运行时。
它只专注一件事：把单板内多进程共享内存通信、生命周期编排与可观测控制面做到极致轻，
在高频感知、端侧模型推理与实时控制链路上替代臃肿的 ROS 2 + DDS。

## 为什么选择 Talos

Talos 的设计宗旨可以凝练为四个词：**轻量、极速、极低资源占用、完全可替代**。

- **轻量**：核心只提供通信、状态机、编排与诊断原语，不内置业务算法、不绑定传感器、不在板端运行重型 GUI。
- **极速**：共享内存零拷贝直通，x86_64 与 Jetson Orin Nano 上 1080p 单向延迟 **P50 1–2 µs / P99 2–27 µs**，事件驱动控制面往返 **P50 13–16 µs**。
- **极低资源占用**：Jetson Orin Nano 上空载纯 Rust 节点稳态 `VmRSS` 仅 **3.59 MB**（x86_64 为 **4.59 MB**），stripped `talos` 二进制 **3.25–3.76 MB**，热路径 Talos 附加堆分配 **0**。
- **完全可替代**：以单一静态二进制完成拓扑拉起、类型驱动诊断、Zstd 自包含 MCAP 录制与 `mmap` 回放、以及标准 Foxglove WebSocket v1 旁路推流，覆盖 ROS 2 + DDS 的单机常用链路。

它面向的是**单块计算板卡内的多进程实时数据面**：相机、IMU、点云、检测框与控制指令在进程间以共享内存零拷贝流动，
生命周期、参数、状态与诊断由统一控制面托管。仓库只保留最小多语言接入模板与合成压测套件，真实算法与桌面工具留在外部仓。

### 四条架构红线

1. **严格单向依赖（DAG）**：下层绝不感知上层；`talos-core` 与 `talos-cli` 零业务消息依赖，`talos-msgs` 只依赖 `talos-abi`。
2. **热路径零附加堆分配**：节点进入 `Running` 后，Talos 侧的附加 `alloc_count` 必须为 `0`；唯一例外是 iceoryx2 0.10.1 每次 loan 固定的一次 chunk handle `Rc`。
3. **核心层 0 `tokio`、0 网络栈**：跨机通信、图像编码与远程可视化全部隔离在独立进程 `talos-bridge` 中，核心运行时零 `tokio`、零网络、零 `toml`/`serde` 解析。
4. **旁路观测零反压**：所有诊断与可视化均以 `Qos::Sensor` 慢消费者身份挂载；PC 端断流、卡顿或崩溃绝不反压上游传感器与控制链路。

## 全景架构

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

talos-bench 位于所有层之上：仅作为评估二进制依赖 L0–L4，绝不反向污染运行时库。
```

| 层级 | 模块 | 核心职责 | 运行时依赖 |
| :--- | :--- | :--- | :--- |
| **L0 契约** | `talos-abi` | 64 字节 `MsgHeader`、错误码、节点状态、控制指令、硬件缓冲区描述符 | **无**（`no_std` 兼容） |
| **L0 消息** | `talos-msgs` | `Imu`、`Odometry`、`Detection2DArray`、`Twist`、`ControlCmd`、`Image`、`CompressedImage`、`PointCloud`、`Tensor`、`PayloadCodec` | `talos-abi` |
| **L1 运行时** | `talos-core` | iceoryx2 零拷贝传输、单线程 `WaitSet`、四态生命周期、Remapping、事件驱动控制面、1 Hz 遥测、类型无关字节视图 | `talos-abi`、`iceoryx2`、`libc`、`thiserror` |
| **L2 编排诊断** | `talos-cli` | 单一 `talos` 二进制：Supervisor、类型驱动诊断、Zstd MCAP 录制/附件与 `mmap` 回放 | `talos-abi`、`talos-core`、`clap`、`serde`/`toml`、`mcap`（`zstd`）、`libc` |
| **L3 跨语言** | `talos-ffi` | C99 ABI（`libtalos_ffi.so`/`.a` + `talos.h`）、Header-only C++20 `talos.hpp`、Python `ctypes`/`memoryview` 绑定、定长/变长 topic、事件驱动接收 | `talos-abi`、`talos-core`、`libc`、`thiserror` |
| **L4 旁路桥接** | `talos-bridge` | 白名单采样、CPU JPEG 缩放、标准 Foxglove WebSocket v1（`serverInfo`/`advertise`/`subscribe`/`unsubscribe`），独立进程按需启动 | `talos-abi`、`talos-core`、`talos-msgs`、`tokio`、`tokio-tungstenite`、`serde_json`、`base64`、`jpeg-encoder` |
| **顶层评估** | `talos-bench` | 合成压测：资源足迹、IPC 延迟与扇出、负载隔离、控制面/混沌、LOC 审计 | `talos-abi`、`talos-msgs`、`talos-core`、`libc`、`anyhow` |
| **最小示例** | `talos-example-minimal` | 27 行有效代码的 Rust 节点模板 | `talos-core`、`talos-msgs` |

### 双轨零拷贝内存模型

轨道 A（定长消息：`Imu`、`Odometry`、`Detection2DArray`、`Twist`、`ControlCmd`）为 `#[repr(C, align(64))]`，首个字段即 `MsgHeader`；轨道 B（`Image`、`CompressedImage`、`PointCloud`、`Tensor`）使用 `loan_slice_uninit` 申请单块连续共享内存：

```text
0   .. 64      MsgHeader    64 B，magic / type_hash / seq / timestamp_ns / payload_len
64  .. 128     MetaHeader   64 B，如 Image 的 width / height / stride / pixel_format 或 CompressedImage 的 codec
128 .. 128+N   Payload      原始或压缩载荷字节流，起始地址天然 64 字节对齐，可直接包装为零拷贝视图
```

具体元数据类型由 `MsgHeader::type_hash`（FNV-1a 64）标识，Rust、C、C++ 与 Python 对同一段字节的解释完全一致。
v0.1 固定使用 `mem_backend = ShmInline`，并在 ABI 中预留 `DmaBuf`/`NVMM` 描述符槽位。

## 实测基准（x86_64 & ARM64 Jetson Orin Nano）

全部负载由 `talos-bench` 在内存中合成，不依赖任何数据集、Bag/MCAP 或模型权重。

| 验收维度 | x86_64（Core i7-14700） | ARM64（Jetson Orin Nano） | 架构红线 | 结果 |
| :--- | :--- | :--- | :--- | :---: |
| 资源足迹 | 空载 `VmRSS` **4.59 MB**；增长 **0 KB**；`talos` **3.76 MB** | 空载 `VmRSS` **3.59 MB**；增长 **0 KB**；`talos` **3.25 MB** | < 8 MB / = 0 / < 15 MB | PASS |
| 热路径分配 | Talos 附加分配 **0** | Talos 附加分配 **0** | = 0 | PASS |
| IPC 延迟 | `Imu` P99 **3 µs**；1080p P99 **2 µs**；4K P99 **10 µs** | `Imu` P99 **3 µs**；1080p P99 **27 µs**；4K P99 **33 µs** | 小消息 P99 < 150 µs；1080p P99 < 250 µs | PASS |
| 1 → 4 扇出（1080p） | P99 **114 µs** | P99 **175 µs**（事件驱动） | < 15% 或 P99 < 250 µs | PASS |
| 高负载隔离（4K 60 Hz） | 抖动 **0.006%**；快消费 **100%**；框架 CPU **0.00%** | 抖动 **0.006%**；快消费 **100%**；框架 CPU **0.00%** | < 0.5% / 100% / < 2% | PASS |
| 控制面往返 | Pause/Resume/Bypass/SetParam P99 **22–123 µs**（CI） | P50 **13–15 µs** / P99 **16–222 µs** | P99 < 2 ms | PASS |
| 混沌自愈 | `kill -9` 恢复 **60 ms**；残留 **0**；`/dev/shm` **100%** | `kill -9` 恢复 **80 ms**；残留 **0**；`/dev/shm` **100%** | < 500 ms / = 0 / 100% | PASS |
| 接入摩擦度 | Rust **27**、C++ **59**、Python **44** 行 | Rust **27**、C++ **59**、Python **44** 行 | < 50 / < 60 / < 60 | PASS |

完整明细、测试拓扑与判定口径见 [docs/BENCHMARK_V0_1.md](docs/BENCHMARK_V0_1.md)；
架构红线与验收标准的原始定义见 [docs/ARCHITECTURE_V0_1.md](docs/ARCHITECTURE_V0_1.md)。

## 快速上手

### 环境要求

- Linux（x86_64 开发机，或 RK3588 / Jetson Orin Nano 等 ARM64 板卡）
- Rust stable（2021 edition，MSRV 1.89）与 Cargo
- 可用的 `/dev/shm`（iceoryx2 共享内存端口依赖，1080p/4K 建议 ≥ 1–2 GB）
- 可选：C/C++ 工具链（FFI 示例）、Python 3（Python 绑定）

### 构建与门禁

```bash
cargo build --release --workspace

# 唯一本地门禁入口（fmt + clippy -D warnings + 全工作区测试 + C11/C++20 头文件校验 + 快速压测）
./scripts/gate.sh
```

### 全链路命令

```bash
# 1. 声明式拉起拓扑（Supervisor + PGID + PR_SET_PDEATHSIG）
./target/release/talos up profile.toml

# 2. 诊断：话题、频率、延迟、资源
talos list
talos hz /cam_front/image --latency
talos top

# 3. 控制面：暂停 / 恢复 / 旁路 / 热更新参数
talos ctl detector pause
talos ctl detector resume
talos ctl detector bypass
talos ctl detector set exposure=2.0

# 4. 无 Schema 录制（支持 Zstd Chunk 压缩与配置附件）与 mmap 回放
talos record --topic /cam_front/image --compress zstd --attach profile.toml --output run.mcap --duration 10
talos play run.mcap --rate 1

# 5. 旁路可视化（Foxglove WebSocket v1）：在 Foxglove Studio 连接 ws://127.0.0.1:8765
./target/release/talos-bridge --topics /cam_front/image,/det_out --fps 5

# 6. 合成压测
cargo run --release -p talos-bench -- --quick    # CI 快速验证
cargo run --release -p talos-bench -- --report   # 完整报告写入 docs/BENCHMARK_V0_1.md

# 7. 打包独立可重定位 C/C++/Python SDK（含 TalosConfig.cmake）
./scripts/package_sdk.sh                         # 产物输出至 dist/talos-sdk/
```

`talos` 未加入 `PATH` 时可用 `./target/release/talos`；`up` 支持 `--only cam,det` 只启动拓扑子集。

### 拓扑与 Profile 示例

```toml
# topology.toml：声明节点、重启策略、环境变量、重映射与初始参数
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

# profile.toml：选择子集并绑定部署细节
topology = "topology.toml"
only = ["camera", "detector"]

[defaults]
cpus = "0-3"                  # 也支持 "0,2-3" 或 "0xF"
priority = 10

[resources]
max_shm_mb = 64               # 单消息共享内存上限

[nodes.detector]
cpus = "2-3"
priority = 20
```

Supervisor 会向子进程注入 `TALOS_REMAP_*`、`TALOS_PARAM_*`、`TALOS_CPU_MASK`、`TALOS_PRIORITY` 与 `TALOS_MAX_*`，
在启动前与退出后回收未被引用的 `iox2_*` 共享内存段，并按指数退避重启失败节点。

## 跨语言接入

Talos 的跨语言边界不复制载荷：`talos_pub_loan_bytes`（变长）与 `talos_pub_loan_fixed`（定长 Track A）返回共享内存可写裸指针，
`talos_sub_take` / `talos_sub_take_timeout` 返回事件驱动的只读头与载荷视图，`talos_sample_release` 释放样本。Python 侧通过 `memoryview` 直接映射同一段内存。

| 语言 | 入口 | 有效代码 | 说明 |
| :--- | :--- | ---: | :--- |
| Rust | [examples/rust-minimal/src/main.rs](examples/rust-minimal/src/main.rs) | 27 行 | 最小 Publisher / Subscriber 节点 |
| C ABI | [crates/talos-ffi/include/talos.h](crates/talos-ffi/include/talos.h) | - | 不透明句柄 + `int32_t` 状态码 |
| C++20 | [crates/talos-ffi/examples/cpp_pubsub.cpp](crates/talos-ffi/examples/cpp_pubsub.cpp) | 59 行 | Header-only RAII 包装 `talos.hpp` |
| Python | [crates/talos-ffi/examples/python_pubsub.py](crates/talos-ffi/examples/python_pubsub.py) | 44 行 | `ctypes` + `memoryview` 零拷贝 |

```bash
# C++：编译并运行发布端
cargo build -p talos-ffi
c++ -std=c++20 -I crates/talos-ffi/include -I crates/talos-msgs/include \
    -I crates/talos-abi/include crates/talos-ffi/examples/cpp_pubsub.cpp \
    -L target/debug -ltalos_ffi -lpthread -ldl -lm -o /tmp/cpp_pubsub
LD_LIBRARY_PATH=target/debug /tmp/cpp_pubsub pub

# Python：运行订阅端
PYTHONPATH=crates/talos-ffi/python TALOS_FFI_LIB=$PWD/target/debug/libtalos_ffi.so \
    python3 crates/talos-ffi/examples/python_pubsub.py sub
```

`cargo test -p talos-ffi --test cross_language` 会编译 C++ 示例并跑通 C++ → Python 与 Python → C++ 双向
1920×1080 BGR 图像（6,220,800 字节载荷）零拷贝交换。

## ARM64 交叉编译与板端实测

```bash
rustup target add aarch64-unknown-linux-gnu
sudo apt install gcc-aarch64-linux-gnu g++-aarch64-linux-gnu   # Debian / Ubuntu 宿主机

export CC_aarch64_unknown_linux_gnu=aarch64-linux-gnu-gcc
export CXX_aarch64_unknown_linux_gnu=aarch64-linux-gnu-g++
export AR_aarch64_unknown_linux_gnu=aarch64-linux-gnu-ar

./scripts/package_sdk.sh --target aarch64-unknown-linux-gnu --out dist/talos-sdk-arm64
```

将 `dist/talos-sdk-arm64/` 复制到板卡（或直接在板端编译）即可复跑验收：

```bash
./talos-bench --quick      # 板端全红线快速验证
./talos-bench --report     # 以板端数据重新生成 BENCHMARK_V0_1.md
./talos list               # 冒烟检查共享内存话题
```

## 参考与致谢

Talos 的实现与设计参考了以下开源项目。所有依赖的具体版本以 `Cargo.lock` 为准，许可证遵循各上游仓库。

- 直接依赖：[iceoryx2](https://github.com/eclipse-iceoryx/iceoryx2)、[tokio](https://github.com/tokio-rs/tokio)（仅 `talos-bridge`）、[tokio-tungstenite](https://github.com/snapview/tokio-tungstenite)、[mcap](https://github.com/foxglove/mcap)（含 `zstd`）、[clap](https://github.com/clap-rs/clap)、[serde](https://github.com/serde-rs/serde) / [toml](https://github.com/toml-rs/toml)、[jpeg-encoder](https://github.com/vstroebel/jpeg-encoder)、[cbindgen](https://github.com/mozilla/cbindgen)。
- 设计参考：[ROS 2](https://github.com/ros2/ros2) / DDS、[Eclipse iceoryx](https://github.com/eclipse-iceoryx/iceoryx)、[Foxglove WebSocket v1](https://github.com/foxglove/ws-protocol)、[MCAP](https://mcap.dev/)、[Spindle Lidar Codec](https://github.com/nightrome/spindle-lidar)、[Rerun](https://github.com/rerun-io/rerun)、[Zenoh](https://github.com/eclipse-zenoh/zenoh)。

## 文档与路线图

- [README.md](README.md)：英文主文档（默认）
- [docs/ARCHITECTURE_V0_1.md](docs/ARCHITECTURE_V0_1.md)：完整架构、四条红线、验收标准与 v0.2+ 演进边界
- [docs/FEATURE_MAP.md](docs/FEATURE_MAP.md)：各命令的成功信号与自动化测试覆盖
- [docs/BENCHMARK_V0_1.md](docs/BENCHMARK_V0_1.md)：x86_64 与 ARM64（Jetson Orin Nano）五维压测明细

| 阶段 | 状态 | 交付 |
| :--- | :---: | :--- |
| Phase 1 | 完成 | L0 `talos-abi` + `talos-msgs`（含 `Twist`/`ControlCmd`/`CompressedImage`/`PayloadCodec`）、C 头文件与布局门禁 |
| Phase 2 | 完成 | L1 `talos-core`：WaitSet、四态机、Remapping、事件驱动控制面、零分配审计 |
| Phase 3 | 完成 | L2 `talos-cli`：Supervisor、进程组级联、`/dev/shm` 回收、Zstd MCAP 录制/附件与 `mmap` 回放 |
| Phase 4 | 完成 | L3 `talos-ffi`（SDK 打包 + CMake）与 L4 `talos-bridge`（Foxglove WebSocket v1） |
| Phase 5 | 进行中 | `talos-bench` x86_64 + ARM64 Jetson Orin Nano 基线已完成；下一步推进外部业务节点 / CARLA 联合仿真与长时 Soak 验证 |

## License

MIT — 见 [LICENSE](LICENSE)。
