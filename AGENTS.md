# AGENTS.md

本文件只记录**机器判不了、必须靠人判断**的项目约束。
凡是能写成检查的，一律不在这里重复，只放索引。规则会随着纠错逐条增加，不追求一次写完。

## 开始前必读

- `docs/ARCHITECTURE_V0_1.md`：分层、双轨内存模型、验收红线
- `docs/FEATURE_MAP.md`：每个命令“跑通”到底长什么样
- `scripts/gate.sh`：唯一门禁入口，改完必须跑

## 机器强制的红线（仅索引）

| 约束 | 强制位置 |
| :--- | :--- |
| crate 严格单向依赖 | `crates/*/tests/architecture.rs` |
| 热路径零附加堆分配 | `crates/talos-core/tests/zero_alloc.rs` |
| unsafe 必须显式块 + SAFETY 说明 | 各 crate 的 `#![deny(...)]` 与 `// SAFETY:` |
| 64B ABI 布局、C/C++ 可编译 | `cbindgen` + `scripts/check_headers.sh` |
| 禁止打印、禁止 `Mutex/RwLock`、禁起线程 | `crates/talos-core/clippy.toml` |
| 业务侧禁止 unsafe | `talos-msgs` 的 `#![forbid(unsafe_code)]` |

## 判断类规则（无自动检查，必须遵守）

**ABI 与内存**

- `MsgHeader` 的 size / align / offset 不得改动；改结构必须同步更新静态断言与 C 头测试。
- ABI 与消息层枚举是跨语言契约，**不得加 `#[non_exhaustive]`**：运行时代码需要构造 `NodeState`、`ControlOp` 等变体，加了会让其他 crate 编译不过。只有库错误类型（如 `talos-core::Error`）和内部配置枚举可以加。
- `MsgHeader::timestamp_ns` 必须在 payload 拷贝完成之后再写入；顺序反了，延迟测量就全部失真。
- v0.1 的 Bypass 只接受“接收 → loan → 单次连续 memcpy → 发送”的直通实现；不要提前引入 DmaBuf 描述符。

**依赖与抽象**

- 新增任何依赖先说明理由并等确认，`talos-abi` / `talos-core` 尤其严格。
- 不写“以后可能用到”的抽象；三行重复好过一个提前引入的 trait。

**注释与文档**

- 注释只解释不变量和“为什么必须这样”，不解释“为什么这次先偷懒”。
- 禁止 `// 临时先这样`、`// 改动面太大先绕过` 这类辩护型注释；真需要例外，写进本文件。
- 不新建 Markdown 文档，除非用户明确要求；说明放本文件或 `docs/`。

**错误与边界**

- 库 crate 用 `thiserror`，应用 / CLI 用 `anyhow`。
- FFI 边界不得 panic：导出函数一律返回 i32 错误码，panic 必须在边界内消除。
- 诊断输出只能在 `talos-cli`；`talos-core` 不打印任何东西。

## 工作流

1. 改完运行 `./scripts/gate.sh`；涉及延迟、内存、分配路径的改动，再运行 `./scripts/verify.sh`，把产物路径贴进 PR。
2. 每次被人纠正，先问“能不能变成一条 lint 或测试”；能就写进对应文件，不能才补进上面的判断类规则。
3. 提交使用 conventional commits：`feat(scope):` / `fix(scope):` / `chore(scope):`。
4. 不提交 `camera_images/`、`camera_selection_v3.xml`、`refence/`。
