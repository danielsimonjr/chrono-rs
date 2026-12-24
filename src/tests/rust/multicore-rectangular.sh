#!/usr/bin/env bash
# Usage: bash multicore-rectangular.sh BUILD OUT
# rectangles.csv: scalar width in bits, A[6], B[6], S[6], v[2],
# A v[3], S A[6], lower(A^T B)[3], lower((S A)^T A)[3].
# mixed.csv: f32 storage of M[9], U[9], sigma[3], V[9], R[9], stretch[9].
# Matrices omit SIMD padding and use column order. S packs 11,21,31,22,32,33.
set -euo pipefail
build=$(realpath "${1:?Provide a configured Chrono build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=${CXX:-$(setting CMAKE_CXX_COMPILER)}
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
math="$root/src/chrono/multicore_math"
tmp=$(mktemp -d "${TMPDIR:-/tmp}/mc-rect.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat >"$tmp/select.h" <<'CPP'
#include "chrono/ChConfig.h"
#undef CHRONO_SIMD_ENABLED
#undef USE_COLLISION_DOUBLE
#ifdef DOUBLE_INPUT
#define USE_COLLISION_DOUBLE
#endif
CPP
cat >"$tmp/sample.cpp" <<'CPP'
#include "chrono/multicore_math/matrix.h"
#include <fstream>
#include <iostream>
#include <iomanip>
#ifdef DOUBLE_INPUT
#include <Eigen/Dense>
#endif
using namespace chrono;

void put(real v) { std::cout << ',' << v; }
void put(real3 p) { put(p.x); put(p.y); put(p.z); }
void put(const Mat32& m) { for(int i:{0,1,2,4,5,6}) put(m[i]); }
void put(const SymMat22& m) { put(m.x11); put(m.x21); put(m.x22); }
void sample(Mat32 a, Mat32 b, SymMat33 s, real2 v) {
    std::cout << 8*sizeof(real);
    put(a); put(b);
    for(int i=0;i<6;++i) put(s[i]);
    put(v.x); put(v.y);
    put(a*v); put(s*a); put(TransposeTimesWithSymmetricResult(a,b));
    put(ConjugateWithTranspose(a,s));
    std::cout << '\n';
}

#ifdef DOUBLE_INPUT
// utest_MCORE_svd.cpp includes a CUDA svd.h absent from this checkout.
// As with multicore-svd.sh, use independent Eigen JacobiSVD in f64,
// Chrono Mat33 polar products and proper U,V, with f32 input and output.
Mat33 pack(const Eigen::Matrix3d& x) {
    return Mat33(x(0,0),x(1,0),x(2,0),x(0,1),x(1,1),x(2,1),x(0,2),x(1,2),x(2,2));
}
void mixed(std::ofstream& out, Mat33 a) {
    Eigen::Matrix3d x;
    for(int j=0;j<3;++j) for(int i=0;i<3;++i) x(i,j)=float(a(i,j));
    Eigen::JacobiSVD<Eigen::Matrix3d> svd(x,Eigen::ComputeFullU|Eigen::ComputeFullV);
    auto u=svd.matrixU(),v=svd.matrixV();
    auto d=svd.singularValues();
    for (int j=0;j<2;++j) {
        Eigen::Index i;
        v.col(j).cwiseAbs().maxCoeff(&i);
        if(v(i,j)<0){ v.col(j)*=-1; u.col(j)*=-1; }
    }
    if (u.determinant()<0) { u.col(2)*=-1; d[2]*=-1; }
    if (v.determinant()<0) { v.col(2)*=-1; d[2]*=-1; }
    Mat33 U=pack(u), V=pack(v), R=MultTranspose(U,V);
    Mat33 S=V*Mat33(real3(d[0],d[1],d[2]))*Transpose(V);
    S=(S+Transpose(S))*.5;
    auto emit=[&](const Mat33& m,bool last=false) {
        for(int j=0;j<3;++j) for(int i=0;i<3;++i)
            out << float(m(i,j)) << ((last && i==2 && j==2)?'\n':',');
    };
    emit(pack(x)); emit(U);
    for(int i=0;i<3;++i) out << float(d[i]) << ',';
    emit(V); emit(R); emit(S,true);
}
#endif
int main(int, char** argv) {
    std::cout << std::setprecision(17);
    sample(Mat32(real3(1,2,3), real3(-1,-2,-3)), Mat32(real3(7,8,9),real3(1,1,1)),
           SymMat33(1,0,0,1,0,1),real2(2,2));
    sample(Mat32(real3(0),real3(0)), Mat32(real3(0),real3(0)),SymMat33(),real2(0,0));
    for(int i=1;i<=12;++i) {
        real r=real(i)/real(7);
        Mat32 a(real3(r,-2,0.375),real3(-r,0,2*r));
        Mat32 b(real3(5-r,2*r,0),real3(r,3,-4));
        sample(a,b,SymMat33(3,r,-r,4,1,-2),real2(-5*r,0.1));
    }
#ifdef DOUBLE_INPUT
    std::ofstream out;
    out.exceptions(std::ios::badbit | std::ios::failbit);
    out.open(argv[1]);
    out << std::setprecision(17);
    const Mat33 x(3.1,-2,1,7,1,-3,-4,-2,2);
    for (real s : {1.,-1.,1e-30,1e30}) mixed(out,x*s);
    mixed(out,Mat33(real3(-2,1,3)));
    mixed(out,Mat33(real3(1e-16,2,3)));
    mixed(out,Mat33(0));
    mixed(out,Mat33(1));
    mixed(out,Mat33(1,2,3,2,4,6,-1,-2,-3));
    mixed(out,Mat33(1,3,2,1,-1,6,2,2,8));
#endif
}
CPP
run() {
    "$compiler" -std=c++17 -O1 -g0 -ffp-contract=off -ffunction-sections -Wl,--gc-sections \
        -I"$root/src" -I"$build" -isystem "$eigen" -include "$tmp/select.h" "$@" \
        "$tmp/sample.cpp" "$math/matrix.cpp" "$math/real3.cpp" -o "$tmp/sample"
    "$tmp/sample" "$tmp/mixed.csv"
}
run >"$tmp/rectangles.csv"
run -DDOUBLE_INPUT >>"$tmp/rectangles.csv"
awk -F, 'NF!=36 || $1!=(NR<=14?32:64){exit 1}END{if(NR!=28)exit 1}' "$tmp/rectangles.csv"
awk -F, 'NF!=48{exit 1}END{if(NR!=10)exit 1}' "$tmp/mixed.csv"
cp "$tmp/rectangles.csv" "$tmp/mixed.csv" "$out/"
