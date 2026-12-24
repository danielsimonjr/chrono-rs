#!/usr/bin/env bash
# Usage: bash core-frame.sh BUILD OUT against shared Chrono_core.
# Two XYZ WXYZ frames, point, force, torque, axis and angle precede each
# row of results. Rotations are active. The matrix is in row-major order.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/frame.cpp" <<'CPP'
#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include "chrono/core/ChFrame.h"

using namespace chrono;

void emit(double v) {
    if (!std::isfinite(v)) throw std::runtime_error("invalid frame sample");
    std::cout << ',' << v;
}
void emit(const ChQuaterniond& q) { emit(q.e0()); emit(q.e1()); emit(q.e2()); emit(q.e3()); }
void emit(const ChVector3d& v) { emit(v.x()); emit(v.y()); emit(v.z()); }
void emit(const ChFramed& frame) { emit(frame.GetPos()); emit(frame.GetRot()); }
void emit(const ChWrenchd& w) { emit(w.force); emit(w.torque); }

void test(const ChFramed& a, const ChFramed& b, ChVector3d v, ChWrenchd w, ChVector3d axis, double angle) {
    // Check the equivalent mixed and in-place operations before exporting.
    auto require = [](bool ok) {
        if (!ok) throw std::runtime_error("frame API disagreement");
    };
    const double tol = 1e-12;
    ChFramed f(a);
    f >>= b; require(f.Equals(b * a, tol));
    f = a; f *= b; require(f.Equals(a * b, tol));
    f = a; f >>= b.GetCoordsys(); require(f.Equals(a >> b, tol));
    f = a; f.Move(b.GetCoordsys()); require(f.Equals(a >> b, tol));
    f = a; f >>= v; require(f.Equals(v * a, tol));
    f = a; f.Move(v); require(f.Equals(a >> v, tol));
    f = a; f >>= b.GetRot(); require(f.Equals(b.GetRot() * a, tol));
    require(ChFramed(a * b.GetCoordsys()).Equals(a * b, tol));
    require((a.GetCoordsys() * b).Equals(a * b, tol));
    require(ChFramed(a.GetCoordsys() >> b).Equals(a >> b, tol));
    require((a >> b.GetCoordsys()).Equals(a >> b, tol));
    require((b.GetRot() >> a).Equals(a * b.GetRot(), tol));
    require((v >> a).Equals(a.TransformPointLocalToParent(v), tol));
    f = a; f.Invert(); require(f.Equals(a.GetInverse(), tol));

    std::cout << a.GetPos().x();
    emit(a.GetPos().y()); emit(a.GetPos().z()); emit(a.GetRot());
    emit(b); emit(v); emit(w); emit(axis); emit(angle);
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            emit(a.GetRotMat()(i,j));
    emit(a.GetRotAngle()); emit(a.GetRotAxis());
    emit(ChFramed(a.GetPos(),a.GetRotMat()));
    emit(ChFramed(a.GetPos(),angle,axis));

    emit(a * v); emit(a / v);
    emit(a.TransformDirectionLocalToParent(v)); emit(a.TransformDirectionParentToLocal(v));
    emit(a.TransformWrenchLocalToParent(w)); emit(a.TransformWrenchParentToLocal(w));
    emit(a * b); emit(a >> b); emit(a.TransformParentToLocal(b)); emit(a.GetInverse());
    emit(a >> v); emit(a >> b.GetRot()); emit(a * b.GetRot());
    emit(a == b); emit(a.Equals(b, 0.25));
    std::cout << '\n';
}

int main() {
    std::cout << std::setprecision(17);
    const ChFramed id;
    const ChFramed a({5,6,7}, ChQuaterniond(1,3,4,5).GetNormalized());
    const ChFramed b({-1,.75,2},{-.5,.5,.5,-.5});
    const ChWrenchd w{{1,-2,4},{-3,.75,.125}};
    test(id,id,{1,2,3},w,VECT_X,0);
    test(a,b,{2,3,4},w,{.6,0,-.8},3.75);
    test(b,a,{-4,1,2},w,{0,-.6,.8},-1.75);
    test(ChFramed({-.125,0,0},QUNIT),id,{2,0,-1},{{0,1,0},VNULL},VECT_Y,-3.5);
    test(ChFramed({.25,0,0},QUNIT),id,VNULL,{{0,0,1},VNULL},VECT_Z,2.);
    test(ChFramed(VNULL,-QUNIT),id,{1,0,0},{VNULL,{0,0,1}},VECT_X,-2.);
    test(ChFramed({1,2,3},-Q_FLIP_AROUND_X),a,{0,1,0},{VNULL,{2,1,-3}},VECT_Z,3.25);
    test(ChFramed({2,1,-3},Q_ROTATE_Z_TO_X),b,{-1,3,2},{{-.5,4,1},VNULL},VECT_Y,-.25);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/frame.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/frame"
"$out/frame" > "$out/cpp.csv"
