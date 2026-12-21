#!/usr/bin/env bash
# Usage: bash core-surface.sh BUILD OUT (shared Chrono_core)
# OUT/cpp.csv: case,U,V followed by xyz triples for position, normal, du,dv,duu,duv,dvv.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/surface.cpp" <<'CPP'
#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include "chrono/geometry/ChSurfaceNurbs.h"

using namespace chrono;

void sample(int id, const ChSurfaceNurbs& surface) {
    // ChBasisToolsNurbsSurfaces::BasisEvaluateDeriv reads vector storage as
    // derivative matrices. Use independent one-sided seven-point differences
    // of Evaluate, staying in [0,1] and within a single span at every sample.
    constexpr double first[] = {-147, 360, -450, 400, -225, 72, -10};
    constexpr double second[] = {812, -3132, 5265, -5080, 2970, -972, 137};
    for (int i = 0; i <= 4; ++i) {
        for (int j = 0; j <= 4; ++j) {
            const double u = i / 4., v = j / 4.;
            const double h = i == 4 ? -1. / 512 : 1. / 512;
            const double k = j == 4 ? -1. / 512 : 1. / 512;
            const auto p = surface.Evaluate(u, v);
            const auto n = surface.GetNormal(u, v);
            ChVector3d du = VNULL, dv = VNULL, duu = VNULL, duv = VNULL, dvv = VNULL;
            for (int a = 1; a <= 6; ++a) {
                const auto x = surface.Evaluate(u + h * a, v) - p;
                const auto y = surface.Evaluate(u, v + k * a) - p;
                du += x * first[a];
                dv += y * first[a];
                duu += x * second[a];
                dvv += y * second[a];
                for (int b = 1; b <= 6; ++b) {
                    const auto xy = surface.Evaluate(u + h * a, v + k * b) - surface.Evaluate(u, v + k * b);
                    duv += (xy - x) * (first[a] * first[b]);
                }
            }
            std::cout << id << ',' << u << ',' << v;
            for (const auto& q : {p, n, du / (60 * h), dv / (60 * k), duu / (180 * h * h),
                                   duv / (3600 * h * k), dvv / (180 * k * k)}) {
                if (!std::isfinite(q.Length()))
                    throw std::runtime_error("Non-finite surface result");
                std::cout << ',' << q.x() << ',' << q.y() << ',' << q.z();
            }
            std::cout << '\n';
        }
    }
}

int main() {
    std::cout << std::setprecision(17);
    sample(0, ChSurfaceNurbs());
    ChMatrixDynamic<ChVector3d> cylinder(3, 2);
    ChMatrixDynamic<> weights(3, 2);
    for (int j = 0; j < 2; ++j) {
        cylinder(0, j) = ChVector3d(1, 0, 2 * j);
        cylinder(1, j) = ChVector3d(1, 1, 2 * j);
        cylinder(2, j) = ChVector3d(0, 1, 2 * j);
        weights(0, j) = weights(2, j) = 1.;
        weights(1, j) = std::sqrt(.5);
    }
    sample(1, ChSurfaceNurbs(2, 1, cylinder, nullptr, nullptr, &weights));

    ChMatrixDynamic<ChVector3d> patch(3, 5);
    ChMatrixDynamic<> w(3, 5);
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 5; ++j) {
            patch(i, j) = ChVector3d(i, .5 * j, .25 * i * j + .125 * j * j);
            w(i, j) = 1. + .125 * ((i + 2 * j) % 4);
        }
    }
    ChVectorDynamic<> ku(5), kv(9);
    ku << -1., -1., 2., 7., 7.;
    kv << 2., 2., 2., 2., 7., 10., 10., 10., 10.;
    sample(2, ChSurfaceNurbs(1, 3, patch, &ku, &kv, &w));
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/surface.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/surface"
"$out/surface" > "$out/cpp.csv"
