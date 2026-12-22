# Talos Feature Map（v0.1）

这张表回答一个问题：**“这个功能算不算跑通了？”**
Agent 改完代码后，应逐项对照本表自检，而不是只说“已实现”。人工 review 也只核对这些可见信号和验证产物。

## 用户可见命令

| 命令 | 成功信号（肉眼可验证） | 自动化覆盖 |
| :--- | :--- | :--- |
| `talos up <profile>` | 打印节点启动；子节点在独立进程组存活；`Ctrl-C` 后子进程全部消失，`/dev/shm` 无残留 | `talos-cli/tests/integration.rs`：`supervisor_restarts_worker_and_cascades_on_sigkill`、`orphan_shm_is_reclaimed_on_next_start` |
| `talos list` | 输出 `TOPIC / TYPE / TYPE_HASH / PAYLOAD / PUBS / SUBS` 表，或 `no active publish-subscribe topics`，退出码 0 | `talos-cli/tests/integration.rs`：`list_reports_topics_or_empty_state` |
| `talos hz <topic> [--latency]` | 按固定周期输出实测频率（及延迟分位数），无 panic；不存在的 topic 返回非零并提示 `is not active` | `integration.rs`：`hz_reports_rate_for_active_topic`、`hz_rejects_unknown_topic` |
| `talos top [--duration]` | 输出各节点 state、WaitSet 周期开销、RSS 表 | `integration.rs`：`top_prints_header_and_exits` |
| `talos ctl <node> <action> [value]` | 返回控制响应；指令往返 P99 < 2 ms | `talos-core/tests/control_plane.rs`；bench 第 4 项 |
| `talos record --topic <topics> -o <file> [--compress zstd] [--attach <cfg>]` | 生成 MCAP 文件（含 `talos.recording` 自包含 metadata、可选 Zstd Chunk 压缩与配置附件），进程按时退出 | `integration.rs`：`mcap_record_play_roundtrip_preserves_raw_slices`、`mcap_zstd_record_embeds_metadata_and_replays_losslessly` |
| `talos play <file>` | 基于只读 `mmap` 回放，订阅端收到的 seq 与录制内容逐条一致 | 同上 |
| `talos-bench --quick` | 五张验收表全部 PASS，任一红线 FAIL 返回非零退出码 | `scripts/gate.sh` 最后一步 |

## 跨语言与旁路

| 能力 | 成功信号 | 自动化覆盖 |
| :--- | :--- | :--- |
| C11 / C++20 头文件 | `-Wall -Wextra -Werror` 编译零告警（含 `Twist`/`ControlCmd`/`CompressedImage`/`PayloadCodec`） | `scripts/check_headers.sh` |
| C++ / Python 零拷贝收发 | 示例可编译并完成 1080p 双向零拷贝收发（兼容 Cargo ≥ 1.100） | `talos-ffi/tests/cross_language.rs` |
| 独立 SDK 打包 | 生成可重定位 `dist/talos-sdk/`（含 `TalosConfig.cmake`） | `scripts/package_sdk.sh` |
| `talos-bridge` Foxglove WS v1 与慢消费者隔离 | 完成 `foxglove.websocket.v1` 协商、`serverInfo`/`advertise`/`subscribe`/`unsubscribe` 及 13B 二进制帧头；慢客户端断网/卡顿不影响上游 | `talos-bridge/tests/isolation.rs` |
| 热路径零附加分配 | 10,000 帧 `alloc_count` 仅等于 iceoryx2 chunk handle 数 | `talos-core/tests/zero_alloc.rs` |

## 验收证据要求

1. 每次改动后必须运行 `./scripts/verify.sh`，产物写到 `target/verify/<时间>-<commit>.md`，PR 里贴这个路径。
2. 涉及延迟、内存、分配路径的改动，额外运行 `./scripts/verify.sh --report`（完整时长标定）。
3. 人工 review 只看两样：**验证产物 + 设计意图**，不逐行读 diff。

## 已知未自动化项

- 无。（`talos hz` / `talos top` 的集成测试已补齐；新增命令时请同步本表，并为其补一条成功信号测试。）
