#!/usr/bin/env bash
# bash core-update-flags.sh BUILD OUT. UpdateFlags of ChUpdateFlags.h. Rows -1,k,0,value give the constants NONE,
# DYNAMICS, JACOBIANS, VISUAL_ASSETS, UPDATE_ALL and UPDATE_ALL_NO_VISUAL in that order (k from 0). Then for each
# operator (0 |, 1 &, 2 ^, 3 ~ of the first set, 4 has_flag, 5 |=, 6 &=, 7 ^=) and each pair of sets from 0, 1, 2, 3,
# 4, 5, 6, 7, 8, 128 and 255 (the second ignored by ~): op,a,b,result as unsigned 8-bit values.
set -euo pipefail
build=$(realpath "${1:?Provide the shared Chrono_core build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
tmp=$(mktemp -d "${TMPDIR:-/tmp}/core-update-flags.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/physics/ChUpdateFlags.h"
#include <iostream>

using namespace chrono;

static unsigned v(UpdateFlags f) {
    return static_cast<unsigned>(static_cast<uint8_t>(f));
}

int main() {
    const UpdateFlags constants[] = {UpdateFlags::NONE,          UpdateFlags::DYNAMICS,   UpdateFlags::JACOBIANS,
                                     UpdateFlags::VISUAL_ASSETS, UpdateFlags::UPDATE_ALL, UpdateFlags::UPDATE_ALL_NO_VISUAL};
    for (int k = 0; k < 6; ++k)
        std::cout << -1 << ',' << k << ',' << 0 << ',' << v(constants[k]) << '\n';
    const unsigned sets[] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 128, 255};
    for (int op = 0; op < 8; ++op)
        for (unsigned a : sets)
            for (unsigned b : sets) {
                if (op == 3 && b != 0)
                    continue;
                UpdateFlags x = static_cast<UpdateFlags>(a), y = static_cast<UpdateFlags>(b);
                unsigned r = 0;
                switch (op) {
                    case 0: r = v(x | y); break;
                    case 1: r = v(x & y); break;
                    case 2: r = v(x ^ y); break;
                    case 3: r = v(~x); break;
                    case 4: r = has_flag(x, y) ? 1 : 0; break;
                    case 5: r = v(x |= y); break;
                    case 6: r = v(x &= y); break;
                    case 7: r = v(x ^= y); break;
                }
                std::cout << op << ',' << a << ',' << b << ',' << r << '\n';
            }
    return 0;
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -I"$root/src" -I"$build" "$tmp/reference.cpp" -o "$tmp/reference"
"$tmp/reference" > "$out/core-update-flags.csv"
