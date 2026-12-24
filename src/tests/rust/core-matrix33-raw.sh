#!/usr/bin/env bash
# Usage: bash core-matrix33-raw.sh BUILD OUT (shared Chrono_core).
# Rows start with angle, axis, quaternion WXYZ, matrix. See core_matrix33_raw.rs
# for output order. Matrices are flattened in row-major order.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/matrix33_raw.cpp" <<'CPP'
#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include "chrono/core/ChMatrix33.h"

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

// Undefined outputs are represented by a validity flag and three zeros.
void optional(const ChVector3d& v) {
    bool ok = std::isfinite(v.x()) && std::isfinite(v.y()) && std::isfinite(v.z());
    scalar(ok);
    vector(ok ? v : VNULL);
}

void emit(double angle, ChVector3d axis, ChQuaterniond q, ChVector3d x, ChVector3d y, ChVector3d z) {
    ChMatrix33d m(x, y, z);
    std::cout << angle;
    vector(axis); quaternion(q); matrix(m);
    matrix(ChMatrix33d(q));
    matrix(ChMatrix33d(angle, axis));
    quaternion(m.GetQuaternion());
    optional(m.GetRodriguesParameters());
    optional(m.GetEulerAnglesZXZ());
    vector(m.GetCardanAnglesZXY());
    vector(m.GetCardanAnglesZYX());
    vector(m.GetCardanAnglesXYZ());
    ChMatrix33d vectors;
    ChVectorN<double,3> values;
    m.SelfAdjointEigenSolve(vectors,values);
    for (int i = 0; i < 3; ++i) scalar(values(i));
    matrix(vectors);
    std::cout << '\n';
}

int main() {
    std::cout << std::setprecision(17);
    // Identity, zero and repeated eigenspaces.
    emit(0,VNULL,QUNIT,VECT_X,VECT_Y,VECT_Z);
    emit(1.5,VNULL,QNULL,VNULL,VNULL,VNULL);
    emit(-1.25,{1,2,3},{.5,0,0,.5},-VECT_X,-VECT_Y,-VECT_Z);
    // Negative trace with the X, Y, Z pivots, respectively.
    emit(2.,{-2,1,0},{1,.5,-.25,.125},{.5,-.25,.5},{2,-2,-.25},{3,.75,-.5});
    emit(.5,{2,2,1},{-.25,2,-1,3},{-1,.5,1},{1,.5,.125},{.25,1,-.25});
    emit(-3.5,{.25,-.125,0},{-1,.5,0,1},{-2,-.25,2},{.875,-1,0},{-.5,.625,.5});
    // Tied pivots, zero and positive trace, out-of-range inverse angles.
    emit(.25,VECT_X,Q_ROTATE_Z_TO_X,{-.25,.75,0},{-1,-.25,1},{0,1,-1});
    emit(3.25,{0,0,3},{-.5,.5,.5,.5},{2,1,-2},{4,-3,2},{-1.5,.25,1});
    emit(-.5,{1,.5,0},{1,1,1,1},{1,2,3},{4,5,6},{7,8,9});
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/matrix33_raw.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/matrix33_raw"
"$out/matrix33_raw" > "$out/cpp.csv"
