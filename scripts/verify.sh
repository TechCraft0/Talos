#!/usr/bin/env bash
#
# 第三层验证入口：跑完整门禁，并生成可贴进 PR 的验收产物。
#
# 用法：
#   ./scripts/verify.sh           # 门禁 + bench --quick，约 1 分钟
#   ./scripts/verify.sh --report  # 额外生成完整时长标定报告（约 10 分钟）
#
# 产物：target/verify/<时间>-<commit>.md

set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

SHA="$(git rev-parse --short HEAD)"
STAMP="$(date +%Y%m%d-%H%M%S)"
OUT_DIR="$ROOT/target/verify"
OUT="$OUT_DIR/${STAMP}-${SHA}.md"
mkdir -p "$OUT_DIR"

{
    echo "# Talos verification artifact"
    echo
    echo "- commit: \`$SHA\`"
    echo "- date: $(date -Is)"
    echo "- host: $(uname -srm)"
    echo
    echo "## Gate"
    echo '```text'
    ./scripts/gate.sh
    echo '```'

    if [[ "${1:-}" == "--report" ]]; then
        echo
        echo "## Acceptance report"
        echo '```text'
        cargo run -q -p talos-bench --release -- --report
        echo '```'
    fi
} 2>&1 | tee "$OUT"

echo
echo "verification artifact: $OUT"
