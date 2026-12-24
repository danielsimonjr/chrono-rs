#!/usr/bin/env bash
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
# Usage: core-eigen.sh BUILD OUT. Matrix (row-major), ascending eigenvalues,
# then the row-major matrix whose columns are the normalized eigenvectors.
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/eigen.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include "chrono/core/ChMatrix33.h"
using namespace chrono;

void emit(double a,double b,double c,double d=0,double e=0,double f=0,double scale=1) {
    ChMatrix33d A, vectors;
    ChVectorN<double,3> values;
    A << a,d,e, d,b,f, e,f,c;
    A *= scale;
    A.SelfAdjointEigenSolve(vectors,values);
    if(!values.allFinite() || !vectors.allFinite()) throw std::runtime_error("nonfinite result");
    for(int i=0; i<9; ++i) std::cout << A(i/3,i%3) << ',';
    for(int i=0; i<3; ++i) std::cout << values(i) << ',';
    for(int i=0; i<9; ++i) std::cout << vectors(i/3,i%3) << (i==8 ? '\n' : ',');
}
int main(){
    std::cout << std::setprecision(17);
    emit(0,0,0);
    emit(2,2,2);
    emit(4,-1,0);
    emit(0,0,0,1);
    emit(3,6,11,-2,3,-6); // 2I + u u^T
    emit(-1,-4,-9,2,-3,6);
    emit(3,6,11+1e-8,-2,3,-6);
    emit(1,1,1,1e-14,0,-1e-14);
    emit(4,6,3,-0.6,0.7,-0.1);
    for(double scale : {1.,1e-280,1e280}) emit(-2,4,1,3,-0.5,0.25,scale);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/eigen.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/eigen"
"$out/eigen" > "$out/cpp.csv"
