#!/usr/bin/env bash
# Usage: bash multicore-svd.sh BUILD OUT
# Packed columns A[9], U[9], sigma[3], V[9], R[9], S[9].
# This checkout contains utest_MCORE_svd.cpp but lacks the CUDA svd.h
# it includes. Extract that test's actual expected float factors. Additional
# double cases use Eigen JacobiSVD with Chrono Mat33 polar products.
set -euo pipefail
build=$(realpath "${1:?Provide a configured Chrono build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=${CXX:-$(setting CMAKE_CXX_COMPILER)}
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
math="$root/src/chrono/multicore_math"
tmp=$(mktemp -d "${TMPDIR:-/tmp}/mc-svd.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
python3 - "$root/src/tests/unit_tests/multicore/utest_MCORE_svd.cpp" > "$tmp/example.h" <<'PY'
import re, sys
text = open(sys.argv[1]).read()
for name in ('A','B'):
    args = re.search(r'const Mat33f '+name+r'\(([^)]+)\)', text)[1]
    print('const Mat33',name+'('+args+');')
for name in ('U','V','SV'):
    args = re.search(r'Assert_near\('+name+r',\s*(?:Mat33f\(|float3\{)([^})]+)',text)[1]
    print('const', 'real3' if name=='SV' else 'Mat33',name+'('+args+');')
PY
cat > "$tmp/config.h" <<'CPP'
#include "chrono/ChConfig.h"
#undef USE_COLLISION_DOUBLE
#define USE_COLLISION_DOUBLE
#undef CHRONO_SIMD_ENABLED
CPP
cat > "$tmp/check.cpp" <<'CPP'
#include "chrono/multicore_math/matrix.h"
#include <Eigen/Dense>
#include <iostream>
#include <iomanip>
#include <stdexcept>
using namespace chrono;
static_assert(sizeof(real)==8);
void put(const Mat33& m) {
    for(int j=0;j<3;++j) for(int i=0;i<3;++i)
        std::cout << m(i,j) << ',';
}
void sample(Mat33 a, Mat33 u, real3 d, Mat33 v, double tol=2e-13) {
    // Polar convention in utest_MCORE_svd.cpp, with U and V in SO(3).
    Mat33 r = MultTranspose(u,v);
    Mat33 s = v * Mat33(d) * Transpose(v);
    s = (s+Transpose(s))*.5;
    if (Norm(r*s-a) > tol*Norm(a) || std::abs(Determinant(r)-1)>tol)
        throw std::runtime_error("invalid polar reconstruction");
    put(a);
    put(u);
    for(int i=0;i<3;++i) std::cout << d[i] << ',';
    put(v);
    put(r);
    for(int j=0;j<3;++j) for(int i=0;i<3;++i)
        std::cout << s(i,j) << (i==2 && j==2 ? '\n' : ',');
}
Mat33 pack(const Eigen::Matrix3d& x) {
    return Mat33(x(0,0),x(1,0),x(2,0),x(0,1),x(1,1),x(2,1),x(0,2),x(1,2),x(2,2));
}
void sample(Mat33 a) {
    Eigen::Matrix3d x;
    for(int j=0;j<3;++j) for(int i=0;i<3;++i) x(i,j)=a(i,j);
    Eigen::JacobiSVD<Eigen::Matrix3d> svd(x,Eigen::ComputeFullU|Eigen::ComputeFullV);
    auto u=svd.matrixU(), v=svd.matrixV();
    auto d=svd.singularValues();
    for(int j=0;j<2;++j){
        Eigen::Index i;
        v.col(j).cwiseAbs().maxCoeff(&i);
        if(v(i,j)<0) { v.col(j)*=-1; u.col(j)*=-1; }
    }
    if(v.determinant()<0){ v.col(2)*=-1; d[2]*=-1; }
    if(u.determinant()<0){ u.col(2)*=-1; d[2]*=-1; }
    sample(a,pack(u),real3(d[0],d[1],d[2]),pack(v));
}
int main() {
    std::cout << std::setprecision(17);
    #include "example.h"
    sample(B,U,SV,V,5e-7);
    sample(B);
    sample(A);
    sample(Transpose(B));
    sample(Mat33(3,-2,1,7,1,-3,-4,-2,2));
    sample(Mat33(real3(3,1,-2)));
    sample(Mat33(real3(-1,-2,4)));
    // Degenerate spectra and rank loss: bases need not be unique.
    sample(Mat33(1));
    sample(Mat33(-1));
    sample(Mat33(0));
    sample(Mat33(1,2,3,2,4,6,-1,-2,-3));
    sample(Mat33(1,3,2,1,-1,6,2,2,8));
    sample(Mat33(0,2,0,-2,0,0,0,0,3));
}
CPP
"$compiler" -std=c++17 -O1 -g0 -ffp-contract=off -ffunction-sections -Wl,--gc-sections \
    -I"$root/src" -I"$build" -isystem "$eigen" -include "$tmp/config.h" \
    "$tmp/check.cpp" "$math/matrix.cpp" "$math/real3.cpp" -o "$tmp/check"
"$tmp/check" > "$out/cpp.csv"
