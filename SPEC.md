# Talos 机器人实时零拷贝框架 (v0.1) 开发与验收规范

## 1. 项目定位与语言要求
* **项目名称**：`Talos`
* **核心定位**：面向嵌入式与实体小车的极简、实时、零拷贝机器人通信框架。底层基于 `iceoryx2` 共享内存，上层提供类似 ROS 2 的直观开发体验（Node / Publisher / Subscriber / Timer / QoS）。
* **语言要求**：
  * **100% 纯 Rust 实现**（Edition 2021，稳定版工具链），不引入 C/C++ 编译链依赖（如 CMake/colcon）。
  * 所有跨进程消息结构体必须强制标注 `#[repr(C)]`，为后续通过 `cbindgen` / `PyO3` 扩展 C++ 和 Python 零拷贝绑定预留 ABI 兼容性。

---

## 2. 工程目录结构（Cargo Workspace）

```text
talos/
├── Cargo.toml                  # Workspace 根配置
├── config/
│   └── launch.toml             # 多节点一键启动配置
├── crates/
│   ├── talos-msgs/             # 纯 #[repr(C)] 零拷贝消息定义
│   ├── talos-core/             # 核心框架（Node, Pub/Sub, QoS, WaitSet Executor）
│   └── talos-cli/              # 命令行运维工具（launch, hz, list）
├── examples/
│   ├── sensor_sim/             # 模拟传感器节点（100Hz IMU + 30Hz 大图）
│   └── algo_sim/               # 模拟算法节点（订阅计算延迟 + 回发控制指令）
└── scripts/
    └── verify_v01.sh           # 自动化测试与验收脚本
```

---

## 3. 核心依赖包清单（Crates）
仅允许使用以下精简依赖，未经允许不得私自引入重型框架：
* **零拷贝通信底座**：`iceoryx2`（通过 `cargo add iceoryx2` 拉取当前最新稳定版）
* **实时与系统控制**：`core_affinity`（CPU 绑核）、`ctrlc`（信号捕获与优雅退出）
* **错误与日志**：`thiserror`（`talos-core` 内部错误定义）、`anyhow`（应用层错误处理）、`tracing` + `tracing-subscriber`（带纳秒/微秒时间戳的结构化日志）
* **配置与命令行**：`clap`（derive 特性，构建 CLI）、`serde` + `toml`（解析 `launch.toml`）
* **时间工具**：直接调用 `std::time` 或 `libc::clock_gettime(CLOCK_MONOTONIC)` 获取单调时钟纳秒戳

---

## 4. 必须实现的功能清单

### 4.1 `talos-msgs`（消息层）
定义以下 `#[repr(C)]` 且派生 `ZeroCopySend` 的结构体：
1. `MsgHeader`：`seq: u64`（递增序号）、`timestamp_ns: u64`（单调时钟纳秒戳）。
2. `ImuMsg`：`header: MsgHeader`、`accel: [f32; 3]`、`gyro: [f32; 3]`。
3. `TwistCmd`：`header: MsgHeader`、`linear_x: f32`、`linear_y: f32`、`angular_z: f32`。
4. `Image640x480`：`header: MsgHeader`、`width: u32`、`height: u32`、`data: [u8; 640 * 480 * 3]`（约 900KB，用于验证高带宽零拷贝）。

### 4.2 `talos-core`（核心框架层）
提供极简的 ROS 2 风格 API，将 `iceoryx2` 的复杂构建器完全隐藏在内部：
1. **`Node`**：
   * `Node::new(name: &str) -> Result<Self>`
   * `.pin_core(core_id: usize) -> Result<Self>`（将当前线程绑定到指定 CPU 核）
   * `create_publisher<T>(topic: &str, qos: Qos) -> Result<Publisher<T>>`
   * `create_subscriber<T, F>(topic: &str, qos: Qos, callback: F) -> Result<()>`
   * `create_timer(period: Duration, callback: F) -> Result<()>`
   * `spin() -> Result<()>`（阻塞式事件循环，收到 `Ctrl+C` 时优雅退出）
2. **`Publisher<T>`**：
   * 必须暴露零拷贝写入接口：`loan_uninit()`（借用共享内存） -> 原地写入 -> `send()`。
3. **`Qos` 策略**：
   * `Qos::Sensor`：最新覆盖模式（历史队列深度为 1，慢消费者不阻塞发布者，始终只拿最新帧）。
   * `Qos::Reliable`：队列缓存模式（历史队列深度如 16，防止控制指令丢失）。

### 4.3 `examples/`（模拟小车闭环）
1. **`sensor_sim`**：独立进程，以 **100Hz** 发布 `/sensor/imu`（`ImuMsg`），以 **30Hz** 发布 `/sensor/cam_front`（`Image640x480`），每帧写入发送时刻的单调时钟纳秒戳和递增 `seq`。
2. **`algo_sim`**：独立进程，订阅 `/sensor/imu` 和 `/sensor/cam_front`，在回调中计算 `now_ns - msg.header.timestamp_ns`，每 100 帧统计并打印一次 **P50 / P99 / Max 延迟（单位：微秒）**，同时向 `/cmd/vel` 发布 `TwistCmd`。支持通过命令行参数 `--slow-ms <N>` 模拟推理耗时卡顿。

### 4.4 `talos-cli`（运维工具）
1. `talos launch <config/launch.toml>`：根据配置并行拉起多个节点进程，接管各子进程 `stdout/stderr` 并附带带颜色的 `[node_name]` 前缀输出；按下 `Ctrl+C` 时向所有子进程发送 `SIGTERM` 并等待其全部安全退出。
2. `talos list`：列出当前活跃的 `iceoryx2` 话题服务。
3. `talos hz <topic>`：订阅指定话题（支持通过参数指定消息类型或通用探测），实时打印当前帧率（Hz）与帧间隔抖动。

---

## 5. 强制实现约束（绝对不可违反的红线）
1. **严禁凭记忆编造 `iceoryx2` API**：`iceoryx2` 版本演进快。编写任何代码前，必须先执行 `cargo add iceoryx2`，并直接查阅本地 `~/.cargo/registry/src/` 中的实际源码和示例，确保所有调用均为当前版本真实存在的 API。
2. **热路径零堆分配**：`talos-msgs` 中严禁出现 `String`、`Vec`、`Box`、`HashMap`；`Publisher::send` 和 `Subscriber` 回调热路径中禁止不必要的动态内存分配。
3. **热路径严禁引入 `tokio`**：`talos-core` 的 `spin()` 必须基于 `iceoryx2` 原生 `WaitSet`（或定时轮询）实现事件驱动，不得引入 `tokio` 等异步运行时。
4. **共享内存零残留**：必须正确处理 `SIGINT` / `SIGTERM`，确保正常退出时 `iceoryx2` 的 Node 和 Service 句柄按顺序 Drop，`/dev/shm` 下不残留僵尸文件。

---

## 6. 分阶段执行流程（严格按顺序推进）
**规则：每完成一个 Phase，必须执行 `cargo check --workspace` 和 `cargo test --workspace`，全部通过并向我汇报结果后，才能进入下一个 Phase。**

* **Phase 1：骨架与消息层**
  * 初始化 Cargo Workspace 与目录结构，拉取依赖，完成 `talos-msgs` 的全部结构体定义及单元测试（验证内存大小与 `ZeroCopySend` 约束）。
* **Phase 2：核心通信层 (`talos-core`)**
  * 实现 `Node`、`Publisher`、`Subscriber`、`Timer`、`Qos` 和 `WaitSet` 事件循环。编写集成测试验证单进程和跨进程收发。
* **Phase 3：模拟闭环 (`examples/`)**
  * 实现 `sensor_sim` 和 `algo_sim`，跑通双进程通信，输出端到端微秒级延迟统计。
* **Phase 4：运维工具 (`talos-cli`) 与验收脚本**
  * 实现 `talos launch`、`talos list`、`talos hz` 及 `config/launch.toml`，编写自动化验收脚本 `scripts/verify_v01.sh`。

---

## 7. 最终测试与验收标准
所有代码完成后，必须通过 `scripts/verify_v01.sh` 及以下全部验收项，才算 v0.1 交付合格：

| 验收维度 | 测试场景 | 量化合格标准（红线） |
| :--- | :--- | :--- |
| **1. 编译与静态检查** | `cargo build --release --workspace` & `cargo clippy --workspace` | 0 Error，无未处理的严重 Warning |
| **2. 1 对多通信** | 启动 1 个 `sensor_sim` + 3 个 `algo_sim` 同时订阅 | 3 个订阅者均正常收到数据，`seq` 连续无乱序 |
| **3. 端到端实时延迟** | `release` 模式下跨进程传输 10,000 帧 | **ImuMsg (100Hz)**：P99 延迟 < 100us<br>**Image640x480 (30Hz)**：P99 延迟 < 500us |
| **4. 零拷贝与内存稳定** | 30Hz 持续传输 900KB 大图运行 5 分钟以上 | 物理内存（RSS）在预热后**绝对恒定**（无泄漏），单核 CPU 占用 < 5% |
| **5. 慢消费者隔离** | `algo_sim --slow-ms 100` 模拟推理阻塞 | `sensor_sim` 发送帧率稳定保持 30Hz 不被阻塞；`algo_sim` 每次拿到的都是最新 `seq` 而非积压旧帧 |
| **6. 混沌与清理测试** | 运行中 `kill -9` 强杀 `algo_sim` 后重启；最后 `Ctrl+C` 停止 `talos launch` | 强杀期间 `sensor_sim` 不崩溃，重启后自动恢复收发；`Ctrl+C` 退出后 `/dev/shm` 无僵尸进程残留 |

