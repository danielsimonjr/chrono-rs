#!/usr/bin/env bash
# Usage: bash core-coordsys.sh BUILD OUT against shared Chrono_core.
# Two XYZ WXYZ frames, point, force, torque, axis and angle precede each
# row of results. A can have raw non-unit coefficients. B is a unit pose.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/coordsys.cpp" <<'CPP'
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

void emit(const ChCoordsysd& c) { emit(c.pos); emit(c.rot); }

void test(const ChCoordsysd& a, const ChCoordsysd& b, ChVector3d v, ChWrenchd w, ChVector3d axis, double angle) {
    auto require = [](bool ok) {
        if (!ok) throw std::runtime_error("coordinate API disagreement");
    };
    const double tol = 1e-12;
    Eigen::Matrix<double,7,1> values;
    values << a.pos.x(),a.pos.y(),a.pos.z(),a.rot.e0(),a.rot.e1(),a.rot.e2(),a.rot.e3();
    ChCoordsysd c(values);
    require(c.Equals(a));
    c.SetIdentity(); require(c == CSYSNORM);
    c = values; require(!(c != a));
    c >>= b; require(c.Equals(b * a, tol));
    c = a; c *= b; require(c.Equals(a * b, tol));
    c = a; c >>= v; require(c.Equals(v * a, tol));
    c = a; c >>= b.rot; require(c.Equals(b.rot * a, tol));
    require((v >> a).Equals(a * v, tol));
    require((b.rot >> a).Equals(a * b.rot, tol));
    c = a; c.Force2D();

    std::cout << a.pos.x();
    emit(a.pos.y()); emit(a.pos.z()); emit(a.rot);
    emit(b); emit(v); emit(w); emit(axis); emit(angle);
    emit(c); emit(c * v);
    emit(ChCoordsysd(a.pos,angle,axis));
    emit(a * v); emit(a / v);
    emit(a.TransformDirectionLocalToParent(v)); emit(a.TransformDirectionParentToLocal(v));
    emit(a.TransformWrenchLocalToParent(w)); emit(a.TransformWrenchParentToLocal(w));
    emit(a * b); emit(a >> b); emit(a.TransformParentToLocal(b));
    emit(a >> v); emit(a >> b.rot); emit(a * b.rot);
    emit(a == b); emit(a.Equals(b, 0.25)); emit(a <= b); emit(a >= b);
    ChFramed frame(v,angle,axis);
    emit(frame * a); emit(b * frame);
    std::cout << '\n';
}

int main() {
    std::cout << std::setprecision(17);
    const ChCoordsysd id;
    const ChCoordsysd a({5,6,7}, ChQuaterniond(1,3,4,5).GetNormalized());
    const ChCoordsysd b({-1,.75,2},{-.5,.5,.5,-.5});
    const ChWrenchd w{{1,-2,4},{-3,.75,.125}};
    test(id,id,{1,2,3},w,VECT_X,0);
    test(a,b,{2,3,4},w,{.6,0,-.8},3.75);
    test(b,a,{-4,1,2},w,{0,-.6,.8},-1.75);
    test(ChCoordsysd({-.125,0,0},QUNIT),id,{2,0,-1},{{0,1,0},VNULL},VECT_Y,-3.5);
    test(ChCoordsysd({.25,0,0},QUNIT),id,VNULL,{{0,0,1},VNULL},VECT_Z,2.);
    test(ChCoordsysd(VNULL,-QUNIT),id,{1,0,0},{VNULL,{0,0,1}},VECT_X,-2.);
    test(CSYSNULL,a,{1,0,-3},w,VECT_X,-.25);
    test(ChCoordsysd({1,2,3},{1,.25,-.5,1.5}),b,{1,3,2},w,VECT_Z,3.25);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/coordsys.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/coordsys"
"$out/coordsys" > "$out/cpp.csv"
