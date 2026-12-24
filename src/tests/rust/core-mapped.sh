#!/usr/bin/env bash
# Usage: bash src/tests/rust/core-mapped.sh BUILD OUT
set -euo pipefail
build=$(realpath "${1:?Provide a Chrono_core shared build directory}")
mkdir -p "${2:?Provide an output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/core-mapped.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/main.cpp" <<'CPP'
#include <cmath>
#include <iomanip>
#include <iostream>
#include "chrono/core/ChFrame.h"
#include "chrono/core/ChVector2.h"
using namespace chrono;

template<int N, class V>
void emit(const V& v) {
    for(int k=0;k<N;++k)
        std::cout << ',' << v.data()[k];
}

int main() {
    std::cout << std::setprecision(17);
    for(int i=0;i<48;++i) {
        double s=(i-21)/16.;
        Eigen::Matrix<double,4,1> a(s, .625+s, i%5-2, -.0625*i);
        Eigen::Matrix<double,1,4> b(1.5-s, .75*i, s/16., 2.-s);
        ChVector2d p(s, -2*s);
        ChVector3d v(a.head<3>()), u(b.tail<3>());
        ChQuaterniond q(a), r(b);
        std::cout << i;
        emit<2>(p); emit<3>(v); emit<3>(u); emit<4>(q); emit<4>(r);

        v.data()[2] = p.data()[1];
        q.data()[0] = p.data()[0];
        v.eigen() += .125 * u.eigen();
        q.eigen() -= .0625 * r.eigen();
        emit<3>(v); emit<4>(q);
        const auto& cv = v;
        const auto& cq = q;
        std::cout << ',' << cv.eigen().dot(u.eigen()) << ',' << cq.eigen().dot(r.eigen());

        u = v.eigen().cross(u.eigen()).eval();
        r = q * r;
        emit<3>(u); emit<4>(r);
        q.Normalize(); v.Normalize(); p.Normalize();
        emit<2>(p); emit<3>(v); emit<4>(q);
        u = (cq.eigen().tail<3>() + cv.eigen()).eval();
        r = (cq.eigen() * -.5).eval();
        emit<3>(u); emit<4>(r);
        std::cout << '\n';
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -ffp-contract=off -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/main.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/check"
"$tmp/check" > "$out/cpp.csv"
