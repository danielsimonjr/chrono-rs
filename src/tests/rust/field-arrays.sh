#!/usr/bin/env bash
# Usage: bash src/tests/rust/field-arrays.sh BUILD OUT (shared Chrono_core)
# Headerless cpp.csv, 17 significant digits: Ch3DArrayOfItems and
# Ch2DArrayOfItems of chrono/fea/multiphysics/ChBuilderVolume.h on int items.
#  0, list() of a 2 × 3 × 4 array after at(i, j, l) = 100 i + 10 j + l
#  1, list() after Resize(3, 2, 2)
#  2, at(1, 1, 1) and at(2, 1, 0) after the resize
#  3, list() of a 3 × 4 array after at(i, j) = 10 i + j
#  4, list() after Resize(2, 5)
#  5, at(1, 2) and at(1, 4) after the resize
#  6, the list sizes of the default 3D and 2D arrays
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/arrays.cpp" <<'CPP'
#include <iostream>
#include <vector>
#include "chrono/fea/multiphysics/ChBuilderVolume.h"

using namespace chrono::fea;

void Row(int id, const std::vector<int>& v) {
    std::cout << id;
    for (int x : v)
        std::cout << ',' << x;
    std::cout << '\n';
}

int main() {
    Ch3DArrayOfItems<int> a(2, 3, 4);
    for (size_t i = 0; i < 2; ++i)
        for (size_t j = 0; j < 3; ++j)
            for (size_t l = 0; l < 4; ++l)
                a.at(i, j, l) = (int)(100 * i + 10 * j + l);
    Row(0, a.list());
    a.Resize(3, 2, 2);
    Row(1, a.list());
    Row(2, {a.at(1, 1, 1), a.at(2, 1, 0)});
    Ch2DArrayOfItems<int> b(3, 4);
    for (size_t i = 0; i < 3; ++i)
        for (size_t j = 0; j < 4; ++j)
            b.at(i, j) = (int)(10 * i + j);
    Row(3, b.list());
    b.Resize(2, 5);
    Row(4, b.list());
    Row(5, {b.at(1, 2), b.at(1, 4)});
    Ch3DArrayOfItems<int> c;
    Ch2DArrayOfItems<int> d;
    Row(6, {(int)c.list().size(), (int)d.list().size()});
}
CPP
"${CXX:-$compiler}" -std=c++17 -O2 -DNDEBUG -I"$root/src" -I"$build" -isystem "$eigen" "$out/arrays.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/arrays"
"$out/arrays" > "$out/cpp.csv"
