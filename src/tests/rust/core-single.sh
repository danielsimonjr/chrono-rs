#!/usr/bin/env bash
# Usage: bash src/tests/rust/core-single.sh BUILD OUT
set -euo pipefail
build=$(realpath "${1:?Provide a Chrono_core shared build directory}")
mkdir -p "${2:?Provide an output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/core-single.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/main.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include "chrono/core/ChMatrix33.h"
#include <cmath>
using namespace chrono;
void emit(ChVector3f a) {
    std::cout << ',' << a.x() << ',' << a.y() << ',' << a.z();
}
void emit(ChQuaternionf q) {
    std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
}
int main() {
    std::cout << std::setprecision(17);
    for (int i = 0; i < 64; ++i) {
        double t = i * .375;
        ChVector3d v(0,0,0);
        ChQuaterniond q(0,0,0,0);
        if (i) {
            v.Set(t-1.1, std::cos(t), std::sin(.2*t));
            q.Set(std::cos(t), std::sin(t), -1.1*t, (i % 2 ? -.3 : .3));
        }
        if (i == 1) {
            v.Set(1e-27,0,0);
            q.Set(0,1e-28,0,0);
        }
        ChVector3f a(v), b(.25f,-2.125f, .75f);
        ChQuaternionf r(q), p(-.5f,.5f,.5f,.5f);
        std::cout << i << ',' << v.x() << ',' << v.y() << ',' << v.z()
                  << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
        emit(a); emit(r); emit(a+b); emit(a-b); emit(a.Cross(b));
        std::cout << ',' << a.Dot(b) << ',' << a.Normalize();
        emit(a);
        std::cout << ',' << r.Normalize();
        emit(r); emit(r*p); emit(r.Rotate(b)); emit(r.RotateBack(b));
        ChMatrix33f m(r);
        for (int row=0;row<3;++row)
            for (int col=0;col<3;++col) std::cout << ',' << m(row,col);
        emit(m*b);
        std::cout << '\n';
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -ffp-contract=off -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/main.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/check"
"$tmp/check" > "$out/cpp.csv"
