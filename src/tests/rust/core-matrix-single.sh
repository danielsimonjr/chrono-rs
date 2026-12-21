#!/usr/bin/env bash
# Usage: bash src/tests/rust/core-matrix-single.sh BUILD OUT
set -euo pipefail
build=$(realpath "${1:?Provide a Chrono_core shared build directory}")
mkdir -p "${2:?Provide an output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/core-matrix-single.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/main.cpp" <<'CPP'
#include <cmath>
#include <iomanip>
#include <iostream>
#include "chrono/core/ChMatrix.h"
using namespace chrono;
template<class Array>
void emit(const Array& m) {
    for(int i=0;i<m.size();++i)
        std::cout << ',' << m.data()[i];
}
int main() {
    std::cout << std::setprecision(17);
    for(int i=0;i<32;++i) {
        ChMatrixDynamic<float> rows(9,10);
        ChMatrixDynamic_col<float> cols(8,9);
        ChVectorN<float,6> x;
        for(int n=0;n<rows.size();++n)
            rows.data()[n] = std::sin(.025*(i+2)*(n-8));
        for(int n=0;n<cols.size();++n)
            cols.data()[n] = std::cos(.017*i+.08*n);
        for(int n=0;n<6;++n)
            x(n) = (i-16)*.02-.75*n;
        int r=i%4,c=i%5;
        ChMatrix66f a = rows.block<6,6>(r,c);
        ChMatrix66f b = cols.block<6,6>(i%3,i%4);
        ChMatrix66f product = a*b;
        ChMatrix66f at = a.transpose();
        ChVectorN<float,6> y = a*x;
        std::cout << i;
        emit(rows); emit(cols); emit(x);
        emit(a); emit(b); emit(at); emit(product); emit(y);
        rows.block<6,6>(r,c) = at;
        cols.block<6,6>(i%3,i%4) = a;
        emit(rows); emit(cols);
        std::cout << '\n';
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -ffp-contract=off -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/main.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/check"
"$tmp/check" > "$out/cpp.csv"
