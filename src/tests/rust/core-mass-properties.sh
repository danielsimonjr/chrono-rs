#!/usr/bin/env bash
# Usage: bash src/tests/rust/core-mass-properties.sh BUILD OUT (shared Chrono_core)
# Headerless OUT/cpp.csv; matrices are nine row-major values.
#   tag 0: ChInertiaUtils::RotateInertia: J, R, both overloads' result.
#   tag 1: ChInertiaUtils::TranslateInertia: J, dist xyz, mass, result.
#   tag 2: CompositeInertia::InertiaShiftMatrix: v xyz, result.
#   tag 3: ChInertiaUtils::InertiaFromCluster: count n, then per body the
#          position xyz, rotation R and local tensor J and the mass, then
#          the total mass, barycenter xyz and total tensor.
#   tag 4: ChMassProperties(mass, com, diagonal, products): inputs, then
#          mass, com and tensor; the (mass, com, inertia) constructor copies.
#   tag 5: CompositeInertia::AddComponent for a solid of 1 kg, a void of
#          1 kg and a solid of 2 kg: mass and whether the COM is NaN after
#          each call.
#   tag 6: ChMassProperties(): mass and com. The tensor is uninitialized.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
compiler=$(setting CMAKE_CXX_COMPILER)
root=$(setting CMAKE_HOME_DIRECTORY)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "$out/core-mass-properties.XXXXXXXX")
trap 'rm -rf "$tmp"' EXIT
cat > "$tmp/probe.cpp" <<'CPP'
#include <cmath>
#include <iomanip>
#include <iostream>
#include <vector>

#include "chrono/core/ChRotation.h"
#include "chrono/physics/ChMassProperties.h"

using namespace chrono;

std::vector<double> row;
void put(double x) { row.push_back(x); }
void put(const ChVector3d& v) { put(v.x()), put(v.y()), put(v.z()); }
void put(const ChMatrix33d& m) {
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            put(m(i, j));
}
void flush() {
    for (size_t i = 0; i < row.size(); ++i)
        std::cout << (i ? "," : "") << row[i];
    std::cout << '\n';
    row.clear();
}

ChMatrix33d mat(std::initializer_list<double> v) {
    ChMatrix33d m;
    auto it = v.begin();
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            m(i, j) = *it++;
    return m;
}

int main() {
    std::cout << std::setprecision(17);
    std::vector<ChMatrix33d> tensors = {
        mat({3, 0, 0, 0, 4, 0, 0, 0, 5}),
        mat({4.25, -0.5, 0.375, -0.5, 3.125, 0.25, 0.375, 0.25, 6.5}),
        // Not symmetric: TranslateInertia mirrors the upper triangle.
        mat({2, 0.75, -0.125, 0.5, 2.5, 0.0625, -0.25, 0.125, 1.75}),
        mat({1e-3, 2e-5, -3e-5, 2e-5, 4e-3, 1e-5, -3e-5, 1e-5, 2.5e-3}),
    };
    std::vector<ChMatrix33d> rotations = {
        ChMatrix33d(1),
        ChMatrix33d(QuatFromAngleAxis(0.7, ChVector3d(1, 2, -0.5).GetNormalized())),
        ChMatrix33d(QuatFromAngleAxis(-2.9, ChVector3d(0, 0.6, 0.8))),
        ChMatrix33d(QuatFromAngleAxis(CH_PI, ChVector3d(1, 0, 0))),
        // Not orthogonal: the C++ applies any matrix.
        mat({1.5, 0.25, 0, -0.125, 0.75, 0.5, 0.0, 0.3, 1.1}),
    };
    for (const auto& J : tensors)
        for (const auto& R : rotations) {
            ChMatrix33d out;
            ChInertiaUtils::RotateInertia(J, R, out);
            ChMatrix33d same = ChInertiaUtils::RotateInertia(J, R);
            put(0), put(J), put(R), put(out);
            for (int k = 0; k < 9; ++k)
                if (out.data()[k] != same.data()[k])
                    return 1;
            flush();
        }
    std::vector<ChVector3d> offsets = {{0, 0, 0}, {0.5, -1.25, 2}, {-3, 0.1, 0.7}, {1e3, -2e3, 5e2}};
    for (const auto& J : tensors)
        for (const auto& d : offsets)
            for (double m : {2.5, -0.75, 0.0}) {
                ChMatrix33d out;
                ChInertiaUtils::TranslateInertia(J, d, m, out);
                ChMatrix33d same = ChInertiaUtils::TranslateInertia(J, d, m);
                for (int k = 0; k < 9; ++k)
                    if (out.data()[k] != same.data()[k])
                        return 1;
                put(1), put(J), put(d), put(m), put(out);
                flush();
            }
    for (const auto& d : offsets) {
        put(2), put(d), put(CompositeInertia::InertiaShiftMatrix(d));
        flush();
    }
    std::vector<ChVector3d> positions = {{0.5, -0.75, 1.25}, {-0.5, 1, 0.25}, {2, 2, -1}, {1e2, 0, 3}, {0, -0.1, 0}};
    std::vector<double> masses = {6, 2, 0.25, 1e-3, 40};
    for (size_t n : {1, 2, 3, 5}) {
        std::vector<ChVector3d> p(positions.begin(), positions.begin() + n);
        std::vector<double> m(masses.begin(), masses.begin() + n);
        std::vector<ChMatrix33d> R, J;
        for (size_t i = 0; i < n; ++i) {
            R.push_back(rotations[i % 4]);
            J.push_back(tensors[(i + 1) % 4]);
        }
        ChMatrix33d total;
        double mass;
        ChVector3d bary;
        ChInertiaUtils::InertiaFromCluster(p, R, J, m, total, mass, bary);
        put(3), put(n);
        for (size_t i = 0; i < n; ++i)
            put(p[i]), put(R[i]), put(J[i]), put(m[i]);
        put(mass), put(bary), put(total);
        flush();
    }
    for (auto [mass, com, diag, prod] : std::vector<std::tuple<double, ChVector3d, ChVector3d, ChVector3d>>{
             {3, {1, 2, 3}, {4, 5, 6}, {0.5, -0.25, 0.125}}, {0.5, {0, 0, 0}, {1, 1, 1}, {0, 0, 0}}}) {
        ChMassProperties p(mass, com, diag, prod);
        ChMassProperties q(p.mass, p.com, p.inertia);
        put(4), put(mass), put(com), put(diag), put(prod), put(q.mass), put(q.com), put(q.inertia);
        flush();
    }
    CompositeInertia composite;
    put(5);
    for (auto [mass, is_void] : std::vector<std::pair<double, bool>>{{1, false}, {1, true}, {2, false}}) {
        composite.AddComponent(ChFramed(ChVector3d(0.5, 0, 0)), mass, ChMatrix33d(0.1), is_void);
        put(composite.GetMass()), put(std::isnan(composite.GetCOM().x()) ? 1 : 0);
    }
    flush();
    ChMassProperties empty;
    put(6), put(empty.mass), put(empty.com);
    flush();
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/probe.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/probe"
"$tmp/probe" > "$tmp/cpp.csv"
mv "$tmp/cpp.csv" "$out/cpp.csv"
