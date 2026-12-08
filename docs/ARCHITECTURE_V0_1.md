# Talos v0.1 架构重设计方案与实施计划

## 一、 目标宗旨与核心设计哲学

### 1. 核心愿景与定位
Talos 是一个面向资源受限嵌入式边缘端（ARM64 架构，如 RK3588、Jetson Orin Nano）的新一代机器人与自动驾驶底层运行时架构。其核心目标凝练为四个词：**轻量、极速、极低资源占用、完全可替代**。

* **纯粹的单机多进程零拷贝底座**：专注于单块计算板卡内的多进程共享内存通信、生命周期调度、编排与可观测性，在高频感知、端侧模型推理与实时控制链路上替代臃肿的 ROS 2 + DDS。
* **底座越薄，生命力越长**：框架只提供通信、状态机、编排与诊断原语，坚决不内置业务算法、不绑定特定传感器或数据集、不在板端运行重型 GUI。
* **v0.1 阶段定位**：本方案作为剥离早期原型历史包袱后的干净起点，优先把**契约边界、零拷贝内存模型、无锁控制面与运维自愈**做到极致并确立量化基准；对于硬件 DMA-BUF 直通、多机网关等高阶特性，在 v0.1 架构中精确预留扩展槽位，随后续真实端侧场景落地逐步演进。

### 2. 四条不可逾越的架构红线
1. **严格单向依赖（DAG）**：下层模块绝对不感知上层存在，核心运行时（`talos-core`）与诊断工具（`talos-cli`）零业务消息依赖。
2. **热路径零分配（Zero Hot-Path Allocation）**：节点进入 `Running` 状态后，Talos 运行时与业务热路径的**附加**堆分配必须为 `alloc_count == 0`。唯一例外是 `iceoryx2 0.10.1` 每次 `loan_uninit` / `loan_slice_uninit` 固定的 chunk handle `Rc`（每次 loan 1 次，属于上游传输句柄开销）；`WaitSet` 只允许在空闲阻塞等待时触发其内部唤醒队列分配，忙时快速路径不进入等待。该口径由 `crates/talos-core/tests/zero_alloc.rs` 以“总分配数 == 样本 loan 数”严格审计。
3. **异步运行时与网络彻底隔离**：核心运行时严禁引入 `tokio` 或网络协议栈；所有跨机通信、图像编码与远程可视化推流全部锁死在独立的旁路进程（`talos-bridge`）中。
4. **旁路观测零反压**：任何诊断工具与远程可视化均以 `Qos::Sensor` 慢消费者身份挂载，调试端断流、卡顿或崩溃绝不影响上游传感器与控制链路。

---

## 二、 仓库分层架构与职责边界（L0 – L4）

整个 Cargo Workspace 划分为 **3 个核心必选层 + 2 个外围适配层**，重型业务算法与桌面可视化工具彻底迁出核心仓库，作为外部消费方验证架构解耦程度。

| 层级 | 模块（Crate） | 核心职责 | 允许依赖 | 严禁越界（红线） |
| :--- | :--- | :--- | :--- | :--- |
| **L0: 契约层** | `talos-abi` | 纯 `#[repr(C)]` 基础原语：`MsgHeader`、错误码、节点状态、控制指令、硬件缓冲区描述符（导出 `talos_abi.h`） | **无**（`no_std` 兼容） | 严禁依赖 `iceoryx2` 或任何运行时库 |
| **L0: 消息层** | `talos-msgs` | 通用标准消息契约：`Image`、`PointCloud`、`Tensor`、`Imu`、`Odometry`、`Detection2DArray`（导出 `talos_msgs.h`） | `talos-abi` | 严禁写死分辨率（如 `640x480`）或特定数据集字段 |
| **L1: 核心运行时** | `talos-core` | `iceoryx2` 零拷贝传输、单线程 `WaitSet`、四态生命周期、启动期 Remapping、无锁控制面与 1Hz 心跳 | `talos-abi`、`iceoryx2`、`libc`/`nix` | **0 `talos-msgs`**、**0 `tokio`**、0 网络、0 配置解析（`toml`/`serde`） |
| **L2: 编排与诊断** | `talos-cli`（产出 `talos`） | 声明式拓扑拉起、PGID 进程监管、`/dev/shm` 自清理、类型驱动诊断（`list/hz/top/ctl`）、MCAP 录制回放 | `talos-abi`、`talos-core`、`toml`/`serde`、`nix` | **0 `talos-msgs`**、0 常驻后台守护进程（Daemon） |
| **L3: 跨语言层** | `talos-ffi` | 极薄 C ABI（`libtalos_ffi.so` + `talos.h`）、Header-only C++20 RAII 包装（`talos.hpp`）、Python 零拷贝视图（`talos-py`） | `talos-abi`、`talos-core` | 不暴露 Rust 专属类型，不在 FFI 边界拷贝载荷 |
| **L4: 旁路桥接层** | `talos-bridge` | 按需白名单订阅、边侧抽帧缩放、JPEG/硬件编码插件、PC 端 Foxglove WebSocket / 远程 Rerun / Zenoh 转发 | `talos-abi`、`talos-core`、`tokio`、网络与编解码库 | 必须作为独立进程运行，实机不启动则开销为 0 |
| **外部消费方** | `examples/` 与外部业务仓 | 仓库内仅保留最小多语言语法模板（<60 LOC）与合成压测套件（`talos-bench`）；真实算法与 GUI 置于外部仓 | 外部通过 `talos-abi` + `talos-core`（或 FFI）挂载 | 严禁将具体感知/控制算法代码合入核心仓库 |

---

## 三、 核心子系统详细设计

### 1. 消息与内存模型（L0）

#### 双轨制零拷贝数据契约
所有跨进程传输基于 `iceoryx2` 共享内存无锁分配器，按载荷特征分为两条轨道：

* **轨道 A：定长强类型消息（`FixedMsg<T>`）**
  * **机制**：通过 `Publisher<T>::loan_uninit()` 直接在共享内存槽位原地构造 `#[repr(C, align(64))]` 结构体。
  * **适用类型**：`Imu`、`Odometry`、`Twist`、`ControlCmd`、`NodeHeartbeat`，以及带固定容量上限的数组消息（如 `Detection2DArray`，内部为 `[Detection2D; 256] + count: u32`，单包约 8 KB，兼顾零切片校验与三端直接访问）。
* **轨道 B：自描述动态切片（`DynamicMsg<M>`）**
  * **机制**：通过 `Publisher<[u8]>::loan_slice_uninit(total_bytes)` 单次申请连续共享内存块，运行时动态适配任意分辨率与点云规模。
  * **适用类型**：`Image`、`PointCloud`、`Tensor`、`CompressedImage`。

#### 64 字节对齐的连续共享内存布局（轨道 B）
| 字节偏移 | 区域名称 | 固定大小 | 核心字段与工程意图 |
| :--- | :--- | :--- | :--- |
| `0 .. 64` | **`MsgHeader`**（L0 契约） | 64 Bytes | `magic`、`version`、`type_hash (u64)`、`seq (u64)`、`timestamp_ns (u64)`、`pub_node_id`、`payload_len`、`mem_backend`、`flags` |
| `64 .. 128` | **`MetaHeader`**（L0 视图头） | 64 Bytes | 如 `ImageMeta`：`width`、`height`、`stride`（显式行跨距，适配 ARM64 NEON 与 RGA/VIC 对齐）、`pixel_format`、`frame_id_hash`、`hw_desc` |
| `128 .. 128+N` | **`Payload`**（原始载荷） | 变长 `N` Bytes | 原始像素/点云/张量字节流，起始地址天然 64 字节对齐，可直接包装为 `&[u8]`、`cv::Mat` 或 NumPy `ndarray` |

#### 确定性内存池与硬件零拷贝演进
* **分级静态 Mempool**：在 `profile.toml` 中预配置固定规格的内存池桶（如 `64 KB`、`1 MB`、`4 MB`、`16 MB` 各自槽位数），启动时一次性分配（可选 `mlock`），运行期实现 $O(1)$ 最佳适配分配，杜绝碎片与缺页中断。
* **类型安全校验**：编译期生成 `type_hash: u64`，建连时强校验收发双方一致，同时将可读类型名写入 `iceoryx2` 服务属性供诊断工具直接展示。
* **硬件零拷贝预留槽位**：v0.1 默认采用 `mem_backend = ShmInline`（CPU 地址空间全链路零拷贝）；`MsgHeader` 与 `MetaHeader` 中同步定死 `mem_backend = DmaBuf | Nvmm` 与 `HwBufferDescriptor`（`pool_id`、`slot_index`、`dma_fd`）字段，为后续阶段通过 UDS `SCM_RIGHTS` 映射实现 V4L2 → RGA/VIC → NPU 零 CPU 拷贝直通预留平滑演进路径。

---

### 2. 核心运行时与控制面（L1 `talos-core`）

#### 单线程 `WaitSet` 事件驱动与三大 QoS
节点主线程由单一 `iceoryx2::waitset::WaitSet` 驱动，同源多路复用**订阅数据到达、周期定时器到期、控制面指令到达**三类事件。所有回调严格串行执行，业务代码无需任何 `Mutex` 锁。

传输层收口为三个语义化 QoS 预设：
* **`Qos::Sensor`**：最新优先（`history=1, depth=1`），允许慢消费者丢帧，下游推理卡顿绝不反压上游传感器。
* **`Qos::State`**：状态保持（`history=1`），新接入节点启动瞬间即可读取最新系统状态或位姿。
* **`Qos::Command`**：可靠队列，无静默丢包，专用于控制指令与服务调用。

#### 四态生命周期与极简 `Node` 接口
| 状态 | 端口与权重状态 | 回调调度与队列策略 | 端侧工程价值 |
| :--- | :--- | :--- | :--- |
| **`Initializing`** | 创建端口、绑定内存池、加载 NPU/GPU 模型 | 执行 `on_init`（冷路径，允许堆分配） | 一次性完成模型与硬件上下文初始化 |
| **`Running`** | 全部端口活跃 | 正常触发强类型订阅回调与 `on_tick`（热路径，0 堆分配） | 常规全速运行态 |
| **`Paused`** | 端口与 NPU/GPU 权重**保持常驻不释放** | 跳过业务计算回调；自动静默排空 `Qos::Sensor` 队列防积压 | 毫秒级切换任务，释放 100% 算力且免去秒级模型重载 |
| **`Bypass`** | 输入/输出端口 `type_hash` 一致时生效 | v0.1：框架层“接收样本 → `loan` → 单次连续 `memcpy` → 发送”，零反序列化直通，跳过业务代码；v0.2 引入 `DmaBuf` 描述符后升级为 128B 句柄零拷贝转发 | 在线旁路图像增强/滤波节点，快速定位链路问题 |

开发者仅需实现 4 个核心钩子：`on_init`（注册强类型订阅回调、发布端与定时器）、`on_tick`（周期控制环）、`on_state_change`（状态迁移清理钩子）、`on_param_update`（动态参数变更通知）。

#### 启动期 Remapping 与无锁 Control Plane
* **逻辑名与物理名分离**：业务代码仅声明逻辑端口名（如 `"image_in"`），启动时由 L2 注入精简环境变量（如 `TALOS_REMAP_image_in=/cam_front/image`）完成透明映射，支持零代码改动并行拉起双模型做 A/B 对比。
* **隐式控制面与遥测**：每个节点自动挂载 `/_talos/ctl/<node_name>`（Request-Response）与 1Hz `/_talos/telemetry` 心跳。运行时参数收口为定长 `#[repr(C)]` `ParamValue` 表（`Bool`、`I64`、`F64`、`[u8; 64]`），在 `WaitSet` 循环间隙毫秒级原位更新，热路径零堆分配。

---

### 3. 编排监管与类型驱动诊断（L2 `talos-cli`）

打包为单一静态二进制 `talos`，不引入常驻后台守护进程（生产环境直接由板端 `systemd` 前台托管）：

* **`talos up <profile.toml>`（声明式编排与 Supervisor）**：
  * 解析 `topology.toml`（节点拓扑与逻辑连接）与 `profile.toml`（子集启用 `--only`、ARM64 CPU 绑核掩码、调度优先级、Mempool 规格）。
  * 创建独立进程组（PGID）并为子进程设置 `PR_SET_PDEATHSIG(SIGKILL)`，主进程退出或强杀时内核自动级联清理全部子节点。
  * 支持节点级分级重启（`never | on-failure | always` + 指数退避）以及启动前/退出时的 `/dev/shm` 孤儿内存段确定性回收。
* **类型驱动零解析诊断**：
  * `talos list`：直读 `iceoryx2` 服务注册表，展示活跃话题、收发端数量、类型名、哈希与载荷大小。
  * `talos hz <topic> [--latency]`：仅读取每帧头部 64B `MsgHeader`（不拷贝、不解析载荷），极低开销统计帧率、丢帧率与 P50/P99 IPC 延迟。
  * `talos top`：聚合所有节点 1Hz 心跳，实时显示运行态、`WaitSet` 循环耗时（P50/P99）、CPU 占比与 RSS 内存。
  * `talos ctl <node> <pause|resume|bypass|set k=v>`：毫秒级动态控制节点状态与热更新参数。
* **无 Schema 录制与回放（`talos record` / `talos play`）**：
  * 直接将 `MsgHeader` + 共享内存原始切片写入标准 **MCAP** 容器（支持全速录制与黑匣子环形触发录制），`talos play` 按原始时间戳间隔还原注入共享内存，实现离线 100% 闭环复现。

---

### 4. 跨语言边界与旁路调试（L3 & L4）

* **L3 跨语言边界（`talos-ffi`）**：
  * 导出纯 C99 ABI（`libtalos_ffi.so` + `talos.h`），通过不透明句柄与 `loan_bytes / commit`、`take / release` 接口向 C++（RKNN / TensorRT / V4L2）直接暴露共享内存可写/只读裸指针。
  * 提供 <200 行 Header-only C++20 RAII 包装（`talos.hpp`）与基于 `ctypes` / `memoryview` 的零拷贝 Python 绑定（`talos-py`）。
* **L4 旁路桥接（`talos-bridge`）**：
  * 随用随起的独立命令（`talos bridge --topics /cam_front/image,/det_out --fps 5`），内置轻量 CPU 抽帧与 JPEG 压缩（同时预留 `FrameEncoder` Trait 槽位供板端挂载 MPP / NVJPEG 硬件编码）。
  * 默认内置 **Foxglove WebSocket** 输出，将重型 2D/3D 渲染与历史缓存 100% 卸载至 PC 端浏览器/桌面客户端（Rerun 仅保留为可选远程 `connect_grpc` 编译特性）。
  * 结合 Remapping，单路相机共享内存零拷贝扇出至两个模型实例（`/ab/det_a` 与 `/ab/det_b`），PC 端 Foxglove 同屏叠加图层并配合 `talos hz` 实现零代码 A/B 对比。

---

## 四、 架构验收标准与压测体系（`talos-bench`）

仓库内置无外部数据集与模型依赖的合成压测套件 `talos-bench`，作为 x86 CI 门禁与 ARM64 板端（RK3588 / Jetson Orin Nano）验收的唯一量化标尺：

| 验收维度 | 核心测试项 | ARM64 端侧验收红线 |
| :--- | :--- | :--- |
| **1. 资源足迹与确定性** | 空载纯 Rust 节点稳态运行 5 分钟；10,000 帧热路径自定义 `GlobalAlloc` 计数统计 | 常驻 `VmRSS` **< 8 MB**（稳态增长 **= 0 KB**）；**Talos 附加热路径堆分配 `alloc_count == 0`**（仅允许 `iceoryx2` 每次 loan 的固定 chunk handle `Rc`）；`talos` 二进制 **< 15 MB** |
| **2. 零拷贝传输延迟** | 跨进程单向延迟（`commit` → 订阅者拿到视图）及 1 Pub → 4 Subs 并发扇出 | ≤8 KB 小消息：**P50 < 50 µs, P99 < 150 µs**；6.2 MB 1080p 动态切片：**P50 < 80 µs, P99 < 250 µs**；4 路扇出 P99 增幅 **< 15%** |
| **3. 高负载隔离能力** | 60Hz 4K 发布 + 60Hz 快消费 + `200ms` 卡顿慢消费 + `talos-bridge` 推流并发压测 10 分钟 | 上游发布周期抖动 **< 0.5%**；快消费者接收率 **100%**；`talos-core` 自身单核 CPU 占用 **< 2%** |
| **4. 控制面与故障自愈** | `talos ctl` 动态指令往返；`kill -9` 强杀算法子节点；`kill -9` 强杀 `talos up` 主进程 | 控制指令生效 **P99 < 2 ms**；单节点崩溃恢复 **< 500 ms** 且零影响上游；主进程强杀后残留进程 **= 0**，重启后 `/dev/shm` **100% 自动回收** |
| **5. 开发者接入摩擦度** | 统计 `examples/` 标准模板有效代码行数（LOC）与 A/B 对比改动量 | Rust 节点模板 **< 50 行**；C++ 推理节点模板 **< 60 行**；新增 A/B 对比算法 **0 行代码改动**（仅 <15 行配置） |

---

## 五、 Talos v0.1 分阶段实施路线图

为保证研发节奏可控、每一步均可独立验证，v0.1 按以下 5 个里程碑推进，并严格区分**v0.1 必选落地项**与**v0.2+ 预留演进项**：

### 阶段划分与交付物

1. **Phase 1：地基契约与双轨消息层（L0）**
   * **交付物**：`talos-abi`、`talos-msgs` crate 及 `cbindgen` 自动生成脚本（产出 `talos_abi.h`、`talos_msgs.h`）。
   * **验证标准**：ABI 结构体大小/对齐（64B）静态断言全绿，C/Rust 双端二进制布局一致。
2. **Phase 2：零拷贝核心运行时（L1）**
   * **交付物**：`talos-core` 五大子模块（`context`、`transport`、`executor`、`wiring`、`control`）及 Rust 最小语法示例（<50 LOC）。
   * **验证标准**：完成单线程 `WaitSet`、四态机（含 `Bypass` 零反序列化直通）、Remapping 与热路径“Talos 附加 `alloc_count == 0`”单元测试；`iceoryx2` 每次 loan 的 chunk handle `Rc` 单独计数。
3. **Phase 3：编排监管与类型驱动 CLI（L2）**
   * **交付物**：单一静态二进制 `talos`（实现 `up / list / hz / top / ctl / record / play`）。
   * **验证标准**：通过 `kill -9` 进程组级联清理、单节点自动重启、`/dev/shm` 残留回收及无 Schema MCAP 录制回放测试。
4. **Phase 4：跨语言边界与旁路调试（L3 & L4）**
   * **交付物**：`talos-ffi`（`libtalos_ffi.so` + `talos.hpp` + `talos-py`）、C++/Python 最小示例（<60 LOC）及 `talos-bridge`（抽帧压缩 + Foxglove WS）。
   * **验证标准**：C++ 节点零拷贝收发 1080p 图像，PC 端 Foxglove 实时渲染图像与检测框，断开 PC 网络后板端主链路零抖动。
5. **Phase 5：基准压测与外部实弹验证（验收收口）**
   * **交付物**：`talos-bench` 合成压测报告（x86 + ARM64 板端基线）及外部独立业务仓库接入验证（1 个板端 C++ 推理节点 + 1 个控制节点）。
   * **验证标准**：全量命中第四章五项量化红线，且**不修改核心仓库一行代码**完成外部算法接入与 A/B 同屏对比。

### v0.1 范围收敛与后续演进边界

| 功能模块 | v0.1 范围（当前计划全力落地） | v0.2+ 预留演进（已留好接口槽位，暂不提前复杂度） |
| :--- | :--- | :--- |
| **内存传输后端** | `ShmInline`（`iceoryx2` 共享内存全链路零拷贝 + 静态分桶 Mempool） | `DmaBuf` / `Nvmm`（通过 UDS `SCM_RIGHTS` 传递 FD，实现 V4L2 → RGA/VIC → NPU 零 CPU 拷贝） |
| **Bridge 图像编码** | CPU 边侧抽帧缩放 + 内置轻量 JPEG 压缩 | 通过 `FrameEncoder` Trait 接入 Rockchip MPP / Jetson NVJPEG 硬件编码 |
| **Bridge 协议出口** | Foxglove WebSocket（默认主力） | Rerun 远程 `connect_grpc` 插件、Zenoh / UDP 多机协同网关 |
| **配置与调度** | `topology.toml` + `profile.toml` 静态注入、CPU 绑核与优先级配置 | 动态拓扑热重载、多板卡时间同步（PTP）状态监测 |
