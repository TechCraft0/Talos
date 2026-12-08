#!/usr/bin/env bash
#
# Phase-1 L0 gate:
#   1. Build talos-abi/talos-msgs so cbindgen regenerates the C headers.
#   2. Compile the C layout assertions with -Wall -Wextra -Werror.
#
# Run from the repository root or from any directory.

set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

cargo build -p talos-abi -p talos-msgs

CC_BIN="${CC:-cc}"
"$CC_BIN" \
    -std=c11 \
    -Wall -Wextra -Werror \
    -I crates/talos-abi/include \
    -I crates/talos-msgs/include \
    -fsyntax-only \
    crates/talos-msgs/tests/c_header_layout.c

echo "headers: talos_abi.h + talos_msgs.h compiled with $CC_BIN (no warnings)"
