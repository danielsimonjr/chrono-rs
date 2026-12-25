#!/usr/bin/env bash
# bash hydraulic-cylinder.sh BUILD OUT
# ChHydraulicCylinder at three strokes of three cylinders, the first with the default dimensions. Headerless cpp.csv:
# piston and rod diameter, initial chamber lengths (2), stroke, speed, pressures (2), GetAreas (2), ComputeChamberLengths (2),
# ComputeChamberVolumes (2), EvalForce.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/hydraulic-cylinder.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include "chrono/physics/ChHydraulicCircuit.h"

using namespace chrono;

int main() {
    std::cout << std::setprecision(17);
    const double sizes[][4] = {{0.08, 0.035, 0.15, 0.15}, {0.12, 0.05, 0.1, 0.4}, {0.05, 0.01, 0.3, 0.07}};
    const double states[][4] = {{0, 0.01, 3.3e6, 4.4e6}, {-0.095, -0.2, 1e5, 7e6}, {0.064, 0.3, 9e6, 2e5}};
    int n = 0;
    for (auto& d : sizes) {
        ChHydraulicCylinder cylinder;
        if (n++ > 0) {
            cylinder.SetDimensions(d[0], d[1]);
            cylinder.SetInitialChamberLengths(d[2], d[3]);
        }
        for (auto& s : states) {
            auto A = cylinder.GetAreas();
            auto L = cylinder.ComputeChamberLengths(s[0]);
            auto V = cylinder.ComputeChamberVolumes(L);
            double F = cylinder.EvalForce(Vec2(s[2], s[3]), s[0], s[1]);
            for (double v : {d[0], d[1], d[2], d[3], s[0], s[1], s[2], s[3], A(0), A(1), L(0), L(1), V(0), V(1)})
                std::cout << v << ',';
            std::cout << F << '\n';
        }
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/cpp.csv"
