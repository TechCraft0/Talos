#!/usr/bin/env bash
#
# Talos 单一门禁入口：本地提交前、以及 Agent 每次改完代码后都必须跑这一条。
#
# 顺序按「便宜且覆盖面广 -> 贵」排列，前一步失败就停下，
# 让修复成本始终花在最便宜的那一层（对应 ARCHITECTURE_V0_1.md 的验收口径）。
#
# 目标总时长：< 5 分钟。门禁跑不动，Agent 就不会跑，等于没有门禁。

set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

step() { printf '\n==> %s\n' "$1"; }

step "fmt: cargo fmt --all -- --check"
cargo fmt --all -- --check

step "lint: cargo clippy --workspace --all-targets -- -D warnings"
cargo clippy --workspace --all-targets -- -D warnings

step "test: cargo test --workspace"
cargo test --workspace

step "abi: scripts/check_headers.sh"
./scripts/check_headers.sh

step "verify: talos-bench --quick"
cargo run -p talos-bench --release -- --quick

printf '\n==> gate: all checks passed\n'
