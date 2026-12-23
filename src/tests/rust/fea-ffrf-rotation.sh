#!/usr/bin/env bash
# Usage: bash src/tests/rust/fea-ffrf-rotation.sh BUILD OUT (shared Chrono_core)
# ffrf_rotation::Skew, LeftCoefficients and InverseLeft (ChFfrfRotation.h) at rotation vectors of 14 lengths in 3
# directions: zero, tiny, both sides of the series switch at |theta|^2 = 0.01, pi, 4 and 6 (near the singularity
# at 2 pi); and ffrf_tolerances::MeasuredLimit (ChFfrfTolerances.h) for eight value pairs.
# Headerless OUT/fea-ffrf-rotation.csv, 24 values per row: row index, theta xyz, a, b, Skew (9), InverseLeft (9),
# row-major. OUT/fea-ffrf-rotation.txt, one line per pair: measured, limit, then the text after a tab.
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/fea-ffrf-rotation.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/rotation.cpp" <<'CPP'
#include <cmath>
#include <iomanip>
#include <iostream>
#include <vector>
#include "chrono/fea/ChFfrfRotation.h"
#include "chrono/fea/ChFfrfTolerances.h"

using namespace chrono::fea;

void Put(const Eigen::Matrix3d& m) {
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
            std::cout << ',' << m(i, j);
}

int main() {
    std::cout << std::setprecision(17);
    std::cerr << std::setprecision(17);
    std::vector<double> lengths{0, 1e-9, 1e-3, 0.05, 0.0999999, 0.1, 0.1000001, 0.5, 1.5, 3.141592653589793,
                                4, 5.5, 6, 6.2};
    std::vector<Eigen::Vector3d> directions{{1, 0, 0}, {1, 2, 3}, {-0.3, 0.8, -0.5}};
    int row = 0;
    for (auto d : directions) {
        d.normalize();
        for (double l : lengths) {
            Eigen::Vector3d t = d * l;
            double a, b;
            ffrf_rotation::LeftCoefficients(t, a, b);
            std::cout << row++ << ',' << t.x() << ',' << t.y() << ',' << t.z() << ',' << a << ',' << b;
            Put(ffrf_rotation::Skew(t));
            Put(ffrf_rotation::InverseLeft(t));
            std::cout << '\n';
        }
    }
    std::vector<std::pair<double, double>> pairs{{1.2345678e-3, 1e-6}, {0, 1}, {-2.5, 1e-12}, {123456789, 0.5},
                                                 {1e-300, 1e300}, {9.9999995e-5, 1e-4}, {-0.0, -3}, {6.02e23, 1}};
    for (auto [m, l] : pairs)
        std::cerr << m << ',' << l << '\t' << ffrf_tolerances::MeasuredLimit(m, l) << '\n';
}
CPP
"$compiler" -std=c++17 -O2 -I"$root/src" -I"$build" -I"$eigen" ${CPATH:+-I"$CPATH"} "$tmp/rotation.cpp" \
    -L"$build/lib" -lChrono_core -Wl,-rpath,"$build/lib" -o "$tmp/rotation"
"$tmp/rotation" > "$out/fea-ffrf-rotation.csv" 2> "$out/fea-ffrf-rotation.txt"
