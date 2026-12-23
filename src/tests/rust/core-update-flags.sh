#!/usr/bin/env bash
# Usage: bash src/tests/rust/core-update-flags.sh BUILD OUT (shared Chrono_core)
# Headerless OUT/cpp.csv: for every pair of the six named UpdateFlags and
# the raw patterns 8 and 255, the operands a and b, then a | b, a & b,
# a ^ b, ~a, has_flag(a, b), and a after |= b, &= b and ^= b.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
compiler=$(setting CMAKE_CXX_COMPILER)
root=$(setting CMAKE_HOME_DIRECTORY)
tmp=$(mktemp -d "$out/core-update-flags.XXXXXXXX")
trap 'rm -rf "$tmp"' EXIT
cat > "$tmp/probe.cpp" <<'CPP'
#include <iostream>
#include <type_traits>

#include "chrono/physics/ChUpdateFlags.h"

using namespace chrono;

int u(UpdateFlags f) { return static_cast<int>(static_cast<std::underlying_type_t<UpdateFlags>>(f)); }

int main() {
    const UpdateFlags all[] = {UpdateFlags::NONE,          UpdateFlags::DYNAMICS,
                               UpdateFlags::JACOBIANS,     UpdateFlags::VISUAL_ASSETS,
                               UpdateFlags::UPDATE_ALL,    UpdateFlags::UPDATE_ALL_NO_VISUAL,
                               static_cast<UpdateFlags>(8), static_cast<UpdateFlags>(255)};
    for (auto a : all)
        for (auto b : all) {
            UpdateFlags o = a, n = a, x = a;
            o |= b;
            n &= b;
            x ^= b;
            std::cout << u(a) << ',' << u(b) << ',' << u(a | b) << ',' << u(a & b) << ',' << u(a ^ b) << ','
                      << u(~a) << ',' << has_flag(a, b) << ',' << u(o) << ',' << u(n) << ',' << u(x) << '\n';
        }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -I"$root/src" -I"$build" "$tmp/probe.cpp" -o "$tmp/probe"
"$tmp/probe" > "$tmp/cpp.csv"
mv "$tmp/cpp.csv" "$out/cpp.csv"
