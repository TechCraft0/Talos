## 改了什么

<!-- 一句话说明动机和影响面，不要贴大段 diff。 -->

## 验证证据

- [ ] 本地跑过 `./scripts/gate.sh`
- [ ] 跑过 `./scripts/verify.sh`，产物：`target/verify/<时间>-<commit>.md`（或贴 CI 的 `talos-verification` artifact）
- [ ] 涉及延迟 / 内存 / 分配路径的改动，附带了 `./scripts/verify.sh --report` 的关键指标

## 自查

- [ ] 没有新增未说明的依赖
- [ ] 未改动 `MsgHeader` 布局；如改动，静态断言与 C 头测试已同步
- [ ] 用户可见行为变化已更新 `docs/FEATURE_MAP.md`
- [ ] 没有提交 `camera_images/`、`camera_selection_v3.xml`、`refence/`

## 审查提示

人工审查只看验证产物和设计意图，不需要逐行读 diff。
