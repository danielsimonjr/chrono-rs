#!/usr/bin/env bash
# Usage: bash src/tests/rust/core-single-frames.sh BUILD OUT
set -euo pipefail
build=$(realpath "${1:?Provide a Chrono_core shared build directory}")
mkdir -p "${2:?Provide an output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/core-single-frames.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/main.cpp" <<'CPP'
#include <cmath>
#include <iomanip>
#include <iostream>
#include "chrono/core/ChFrame.h"
#include "chrono/core/ChVector2.h"
using namespace chrono;
template<class Real>
void emit(const ChVector2<Real>& a) { std::cout << ',' << a.x() << ',' << a.y(); }
template<class Real>
void emit(const ChVector3<Real>& a) { std::cout << ',' << a.x() << ',' << a.y() << ',' << a.z(); }
void emit(const ChCoordsysf& a) {
    emit(a.pos);
    std::cout << ',' << a.rot.e0() << ',' << a.rot.e1() << ',' << a.rot.e2() << ',' << a.rot.e3();
}
void emit(const ChWrenchf& w) { emit(w.force); emit(w.torque); }
int main() {
    std::cout << std::setprecision(17);
    for (int i=0;i<48;++i) {
        float s=i*.175f;
        ChQuaternionf a(1.-s,std::sin(s), -s*.25f, std::cos(s)), b(.25f+s, .5f-.125f*s,-.3f,.15f);
        a.Normalize(); b.Normalize();
        ChCoordsysf ca({s,-2*s,s-.25f},a), cb({.75f-s,-.12f,.25f*s},b);
        ChFramef fa(ca),fb(cb);
        ChWrenchf w={{.7f,s-1,-.5f*s},{s,.3f,-.6f}};
        ChVector2d source(i?i/7.:0.,i?std::sin(s):0.);
        ChVector2f v(source),u(.3f,-.875f);
        ChVector3i ints(-i,i+1,i%7-3);
        ChVector2i pair(ints.x(),ints.y());
        double scale=(i-25)*.10000000001;
        std::cout << i;
        emit(ca); emit(cb); emit(w); emit(source);
        std::cout << ',' << scale;
        emit(ints); emit(pair);
        emit(ChVector3b(ints)); emit(ChVector2b(pair)); emit(scale*ints);
        emit(v); emit(v+u); emit(v-u); emit(v*u);
        std::cout << ',' << v.Dot(u) << ',' << v.Normalize();
        emit(v);
        emit(ca.TransformLocalToParent(cb)); emit(ca.TransformParentToLocal(cb));
        emit(fa.GetInverse().GetCoordsys()); emit((fa*fb).GetCoordsys());
        emit(fa.TransformPointLocalToParent(w.force)); emit(fa.TransformPointParentToLocal(w.force));
        emit(fa.TransformDirectionLocalToParent(w.force)); emit(fa.TransformDirectionParentToLocal(w.force));
        emit(fa.TransformWrenchLocalToParent(w)); emit(fa.TransformWrenchParentToLocal(w));
        emit(ca.TransformWrenchLocalToParent(w)); emit(ca.TransformWrenchParentToLocal(w));
        std::cout << '\n';
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -ffp-contract=off -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/main.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/check"
"$tmp/check" > "$out/cpp.csv"
