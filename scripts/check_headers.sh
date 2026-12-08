#!/usr/bin/env bash
#
# Header gate:
#   1. Build talos-abi / talos-msgs / talos-ffi so cbindgen regenerates the C headers.
#   2. Compile the L0 layout assertions as C11 and C++20.
#   3. Compile the FFI header and the header-only C++20 wrapper with
#      -Wall -Wextra -Werror.
#
# Run from the repository root or from any directory.

set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

cargo build -p talos-abi -p talos-msgs -p talos-ffi

CC_BIN="${CC:-cc}"
CXX_BIN="${CXX:-c++}"
HEADER_TEST="crates/talos-msgs/tests/c_header_layout.c"
FFI_C_TEST="crates/talos-ffi/tests/c_header_layout.c"
FFI_CPP_TEST="crates/talos-ffi/tests/cpp_header_layout.cpp"
INCLUDES=(-I crates/talos-abi/include -I crates/talos-msgs/include -I crates/talos-ffi/include)

"$CC_BIN" \
    -std=c11 -x c \
    -Wall -Wextra -Werror \
    "${INCLUDES[@]}" \
    -fsyntax-only \
    "$HEADER_TEST"
echo "headers: talos_abi.h/talos_msgs.h compiled as C11 with $CC_BIN (no warnings)"

"$CC_BIN" \
    -std=c11 -x c \
    -Wall -Wextra -Werror \
    "${INCLUDES[@]}" \
    -fsyntax-only \
    "$FFI_C_TEST"
echo "headers: talos.h compiled as C11 with $CC_BIN (no warnings)"

if command -v "$CXX_BIN" >/dev/null 2>&1; then
    "$CXX_BIN" \
        -std=c++20 -x c++ \
        -Wall -Wextra -Werror \
        "${INCLUDES[@]}" \
        -fsyntax-only \
        "$HEADER_TEST"
    echo "headers: talos_abi.h/talos_msgs.h compiled as C++20 with $CXX_BIN (no warnings)"

    "$CXX_BIN" \
        -std=c++20 -x c++ \
        -Wall -Wextra -Werror \
        "${INCLUDES[@]}" \
        -fsyntax-only \
        "$FFI_CPP_TEST"
    echo "headers: talos.h/talos.hpp compiled as C++20 with $CXX_BIN (no warnings)"
else
    echo "headers: C++20 compiler '$CXX_BIN' not found, skipped"
    exit 1
fi
