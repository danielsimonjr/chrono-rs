#!/usr/bin/env bash
# Usage: bash core-matrix33.sh BUILD OUT (shared Chrono_core).
# Rows start with a, b, axis, angle and quaternion WXYZ. See core_matrix33.rs
# for output order. Matrices are flattened in row-major order.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/matrix33.cpp" <<'CPP'
#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include "chrono/core/ChMatrix33.h"
#include "chrono/core/ChMatrixMBD.h"

using namespace chrono;

void scalar(double x) {
    if (!std::isfinite(x))
        throw std::runtime_error("nonfinite matrix fixture");
    std::cout << ',' << x;
}
void vector(const ChVector3d& v) { scalar(v.x()); scalar(v.y()); scalar(v.z()); }
void quaternion(const ChQuaterniond& q) { scalar(q.e0()); scalar(q.e1()); scalar(q.e2()); scalar(q.e3()); }
void matrix(const ChMatrix33d& m) {
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            scalar(m(i, j));
}

void emit(ChVector3d a, ChVector3d b, ChVector3d axis, double angle, ChQuaterniond q) {
    std::cout << a.x();
    scalar(a.y()); scalar(a.z()); vector(b); vector(axis); scalar(angle); quaternion(q);

    ChMatrix33d inertia(a, b), columns(a, b, axis), r(q);
    ChMatrix33d world = r * inertia * r.transpose();
    matrix(ChMatrix33d(angle));
    matrix(ChMatrix33d(a));
    matrix(inertia);
    matrix(TensorProduct(a, b));
    matrix(columns);
    matrix(ChStarMatrix33<>(a));
    matrix(ChMatrix33d(angle, axis));
    matrix(r);
    matrix(world);
    quaternion(r.GetQuaternion());
    vector(columns.GetAxisX()); vector(columns.GetAxisY()); vector(columns.GetAxisZ());
    vector(columns.transpose() * a);

    ChMatrix33d m;
    m.SetFromEulerAnglesZXZ(a); matrix(m); vector(m.GetEulerAnglesZXZ());
    m.SetFromCardanAnglesZXY(a); matrix(m); vector(m.GetCardanAnglesZXY());
    m.SetFromCardanAnglesZYX(a); matrix(m); vector(m.GetCardanAnglesZYX());
    m.SetFromCardanAnglesXYZ(a); matrix(m); vector(m.GetCardanAnglesXYZ());
    m.SetFromRodriguesParameters(b); matrix(m); vector(m.GetRodriguesParameters());

    ChMatrix33d axes;
    ChVectorN<double,3> moments;
    world.SelfAdjointEigenSolve(axes, moments);
    for (int i = 0; i < 3; ++i)
        scalar(moments(i));
    std::cout << '\n';
}

int main() {
    std::cout << std::setprecision(17);
    // Identity, each half-turn pivot, zero trace and the sign choice for q and -q.
    emit({0,0,0}, {0,0,0}, {1,0,0}, 0, {1,0,0,0});
    emit({1,1,1}, {0,0,0}, {0,1,0}, .4, {0,-1,0,0});
    emit({1,.75,1.25}, {-.1,.05,-.2}, {0,0,1}, -2.5, {0,0,-1,0});
    emit({.25,-.5,.75}, {.5,1,2}, {.6,.8,0}, 3.141592653589793, {0,0,0,-1});
    emit({-.25,.5,-.75}, {1.5,-1.25,.25}, {0,-.8,.6}, -1.5, {-.5,-.5,-.5,-.5});
    emit({.2,-.3,.7}, {-1.5,.5,.75}, {-.8,0,.6}, 1.23, {-.6,0,.8,0});
    emit({.2,-.3,.7}, {-1.5,.5,.75}, {-.8,0,.6}, 1.23, {.6,0,-.8,0});
    emit({3,1.25,2}, {.1,-.05,-.125}, {0,0,-1}, -4.2, {.8,.36,.48,0});
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/matrix33.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/matrix33"
"$out/matrix33" > "$out/cpp.csv"
