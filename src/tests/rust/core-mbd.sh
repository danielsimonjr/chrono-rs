#!/usr/bin/env bash
# Usage: bash core-mbd.sh BUILD OUT (shared Chrono_core)
# OUT/cpp.csv has 194 fields per row. Inputs q,p,v,w (WXYZ, XYZ), then
# Fp,Fm,Gl,Gw, A(v),A(v,w), star(q), semi-transpose, semi-negation,
# Fp Fm^T, four M p, four M^T v, explicit Gl^T v, two direct Gl products,
# A(v) w, A(v,w) vec(p), and the three quaternion stars applied to p.
# Every matrix uses logical row order, including Eigen column-major storage.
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

void probe(const ChQuaterniond& q, const ChQuaterniond& p, const ChVector3d& v, const ChVector3d& w) {
    std::cout << q.e0();
    emit(q.GetVector());
    emit(p);
    emit(v);
    emit(w);
    std::array<ChMatrix34<>, 4> maps{ChFpMatrix34<>(q), ChFmMatrix34<>(q), ChGlMatrix34<>(q), ChGwMatrix34<>(q)};
    for (const auto& m : maps)
        emit(m);
    ChStarMatrix33<> a(v), ab(v, w);
    emit(a);
    emit(ab);
    ChStarMatrix44<> left(q), right(q), conjugate(q);
    right.semiTranspose();
    conjugate.semiNegate();
    emit(left);
    emit(right);
    emit(conjugate);
    emit((maps[0] * maps[1].transpose()).eval());
    for (const auto& m : maps)
        emit(m * p);
    for (auto& m : maps)
        emit(m.transpose() * v);
    ChMatrix43<> transpose = maps[2].transpose();
    emit(transpose * v);
    emit(ChGlMatrix34<>::Gl_times_q(q, p));
    emit(ChGlMatrix34<>::GlT_times_v(q, v));
    emit(a * w);
    emit(ab * p.GetVector());
    emit(left * p);
    emit(right * p);
    emit(conjugate * p);
    std::cout << '\n';
}

int main() {
    std::cout << std::setprecision(17);
    const ChQuaterniond p(-.375, .125, -.5, .875);
    const ChVector3d v(.75, -2., .25), w(.5, 1.25, -1.);
    probe({1, 0, 0, 0}, p, v, w);
    probe({0, 1, 0, 0}, p, w, v);
    probe({0, 0, 1, 0}, p, v, v);
    probe({0, 0, 0, 1}, p, -w, v);
    probe({.5, -.5, .5, .5}, p, v, w);
    probe({-.5, .5, -.5, -.5}, -p, -v, -w);
    probe({0, 0, 0, 0}, p, VNULL, v);
    probe({-2.5, .25, 1.5, -.75}, {1.5, -1., 2., .3125}, w, -v);
    probe({.125, -.2, 2.5, -.4}, {-.7, .29, .1, .77}, {1.1, 2.2, 3.3}, {-1., .1, .5});
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/probe.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/probe"
"$tmp/probe" > "$tmp/cpp.csv"
mv "$tmp/cpp.csv" "$out/cpp.csv"
