#!/usr/bin/env bash
# Usage: bash core-mbd-products.sh BUILD OUT (shared Chrono_core)
# Rows start with q,p,v then A(3x4),B(4x3),C(4x4) in native memory order.
# Outputs use logical rows. All inputs are dyadic, so these examples check
# both arithmetic order under cancellation and exact coefficient layout.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
compiler=$(setting CMAKE_CXX_COMPILER)
root=$(setting CMAKE_HOME_DIRECTORY)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "$out/core-mbd.XXXXXXXX")
trap 'rm -rf "$tmp"' EXIT
cat > "$tmp/probe.cpp" <<'CPP'
#include <array>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include "chrono/core/ChMatrixMBD.h"

using namespace chrono;

void field(double x) {
    if (!std::isfinite(x))
        throw std::runtime_error("non-finite matrix result");
    std::cout << ',' << x;
}

void emit(const ChVector3d& v) {
    for (int i = 0; i < 3; ++i)
        field(v[i]);
}

void emit(const ChQuaterniond& q) {
    for (int i = 0; i < 4; ++i)
        field(q[i]);
}

template <class Matrix>
void emit(const Matrix& m) {
    for (int i = 0; i < m.rows(); ++i)
        for (int j = 0; j < m.cols(); ++j)
            field(m(i, j));
}

void probe(const ChQuaterniond& q, const ChQuaterniond& p, const ChVector3d& v, int seed) {
    ChMatrix34<> A;
    ChMatrix43<> B;
    ChStarMatrix44<> C(q);
    for (int i = 0; i < 12; ++i) {
        A.data()[i] = (i * 7 % 19 - seed) / 8.;
        B.data()[i] = (i * 5 % 17 + seed - 9) / 16.;
    }
    // Distinct off-diagonal entries verify sign flips, not a literal
    // transpose, in the lower-right block of a general coefficient matrix.
    for (int i = 0; i < 16; ++i)
        C.data()[i] = (i * 3 % 23 - 2 * seed) / 4.;

    std::cout << q.e0();
    emit(q.GetVector()); emit(p); emit(v);
    for (int i = 0; i < 12; ++i) field(A.data()[i]);
    for (int i = 0; i < 12; ++i) field(B.data()[i]);
    for (int i = 0; i < 16; ++i) field(C.data()[i]);

    ChGlMatrix34<> g(q);
    emit(ChGlMatrix34<>::Gl_times_q(q, p));
    emit(ChGlMatrix34<>::GlT_times_v(q, v));
    emit(g * p); emit(g.transpose() * v);
    emit(B); emit(A * p); emit(B * v); emit(A.transpose() * v); emit(C * p);
    auto st = C;
    st.semiTranspose(); emit(st);
    auto sn = C;
    sn.semiNegate(); emit(sn);
    st.semiNegate(); emit(st);

    const ChVector3d x(.5,1.125,-.375), y(-.25,.75,1.5);
    ChStarMatrix33<> S(x), T(x,y);
    emit((S * T).eval()); emit((T * A).eval());
    emit((A * B).eval()); emit((A * C).eval());
    emit((B * S).eval()); emit((B * A).eval());
    emit((C * B).eval()); emit((C * C.transpose()).eval());
    emit((ChFpMatrix34<>(q) * C).eval());
    emit((ChFmMatrix34<>(q) * C).eval());
    emit((g * C).eval());
    emit((ChGwMatrix34<>(q) * C).eval());
    std::cout << '\n';
}

int main() {
    std::cout << std::setprecision(17);
    const double large = 0x1p54;
    probe({.5,.5,.5,.5},{0,1,large,large},{1,large,large},1);
    probe({.5,.5,.5,.5},{0,1,-large,large},{1,-large,large},2);
    probe({.5,.5,.5,.5},{0,1,large,-large},{1,large,-large},3);
    probe({-.5,.5,.5,-.5},{-large,large,.25,.125},{large,-large,-.5},4);
    probe({0,0,0,0},{1,-2,.5,4},VNULL,5);
    probe({-2.5,.75,-.125,3},{2,-1,3,-.5},{1.25,-2,.125},6);
    probe({0x1p100,0x1p99,-0x1p101,-0x1p98},{0x1p-96,0x1p-100,0,-0x1p-99},{0x1p-98,0,-0x1p-97},7);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/probe.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/probe"
"$tmp/probe" > "$tmp/cpp.csv"
mv "$tmp/cpp.csv" "$out/cpp.csv"
