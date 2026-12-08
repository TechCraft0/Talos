#!/usr/bin/env bash
#
# Phase-1 L0 gate:
#   1. Build talos-abi/talos-msgs so cbindgen regenerates the C headers.
#   2. Compile the layout assertions as C11 and (if available) C++20 with
#      -Wall -Wextra -Werror.
#
# Run from the repository root or from any directory.

set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

cargo build -p talos-abi -p talos-msgs

CC_BIN="${CC:-cc}"
CXX_BIN="${CXX:-c++}"
HEADER_TEST="crates/talos-msgs/tests/c_header_layout.c"
INCLUDES=(-I crates/talos-abi/include -I crates/talos-msgs/include)

"$CC_BIN" \
    -std=c11 -x c \
    -Wall -Wextra -Werror \
    "${INCLUDES[@]}" \
    -fsyntax-only \
    "$HEADER_TEST"
echo "headers: compiled as C11 with $CC_BIN (no warnings)"

if command -v "$CXX_BIN" >/dev/null 2>&1; then
    "$CXX_BIN" \
        -std=c++20 -x c++ \
        -Wall -Wextra -Werror \
        "${INCLUDES[@]}" \
        -fsyntax-only \
        "$HEADER_TEST"
    echo "headers: compiled as C++20 with $CXX_BIN (no warnings)"
else
    echo "headers: C++20 compiler '$CXX_BIN' not found, skipped"
fi
