#!/usr/bin/env bash
# Usage: bash multicore-matrix.sh BUILD OUT. Requires a configured Chrono tree.
# Columns: A[9], B[9], u[3], v[3], s, then outputs in Operation::ALL order.
# Matrices are packed by columns, with unused SIMD lanes omitted.
set -euo pipefail
build=$(realpath "${1:?Provide a configured Chrono build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=${CXX:-$(setting CMAKE_CXX_COMPILER)}
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
math="$root/src/chrono/multicore_math"
tmp=$(mktemp -d "${TMPDIR:-/tmp}/mc-matrix.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT

# Select both implementations in the original math sources even if Chrono_core
# itself was compiled without SIMD. Do not change the shared build headers.
cat > "$tmp/select.h" <<'CPP'
#include "chrono/ChConfig.h"
#undef USE_COLLISION_DOUBLE
#define USE_COLLISION_DOUBLE
#undef CHRONO_SIMD_ENABLED
#ifdef TEST_AVX
#undef CHRONO_HAS_AVX
#define CHRONO_HAS_AVX
#define CHRONO_SIMD_ENABLED
#endif
#include "chrono/multicore_math/simd.h"
#if defined(TEST_AVX) != defined(USE_AVX) || defined(USE_SSE)
#error Unexpected SIMD backend
#endif
CPP
cat > "$tmp/check.cpp" <<'CPP'
#include "chrono/multicore_math/matrix.h"
#include <iostream>
#include <iomanip>
using namespace chrono;
static_assert(sizeof(real)==8);
void put(real x){ std::cout << x << ','; }
void put(real3 v){ for(int i=0;i<3;++i) put(v[i]); }
void put(const SymMat33& m){ for(int i=0;i<6;++i) put(m[i]); }
void put(const Mat33& m){ for(int j=0;j<3;++j) put(m.col(j)); }
void sample(const Mat33& a,const Mat33& b,const real3& u,const real3& v,real s){
    put(a); put(b); put(u); put(v); put(s);
    put(a*b); put(TransposeMult(a,b)); put(MultTranspose(a,b)); put(a*u);
    put(Transpose(a)); put(NormalEquationsMatrix(a)); put(OuterProduct(u,v));
    put(SkewSymmetric(u)); put(a+b); put(a-b); put(a*s); put(Abs(a));
    put(Determinant(a)); put(Trace(a)); put(Adjoint(a)); put(AdjointTranspose(a));
    put(Inverse(a)); put(InverseTranspose(a)); put(Norm(a)); put(NormSq(a));
    put(InnerProduct(a,b)); put(DoubleDot(a,b)); put(LargestColumnNormalized(a));
    put(SkewSymmetricAlt(u));
    Mat33 d=DiagMat33(u)*a;
    for(int j=0;j<3;++j) for(int i=0;i<3;++i)
        std::cout << d(i,j) << (i==2 && j==2 ? '\n' : ',');
}
int main(){
    std::cout << std::setprecision(17);
    // utest_MCORE_matrix.cpp, plus singular, reversed and repeated-column cases.
    Mat33 a(1,2,4,5,6,7,8,9,10), b(10,2,4,7,2,5,8,3,1);
    Mat33 c(1,0,5,2,1,6,3,4,0), d(-24,20,-5,18,-15,4,5,-4,1);
    real3 u(1,2,3), v(6,7,8);
    sample(a,b,u,v,3.1);
    sample(c,d,v,u,-0.25);
    sample(d,c,u,v,1);
    sample(Mat33(0,6.4,3.2,4,-0.8,3.2,6.4,3.2,5.6),a,v,u,0.2);
    sample(Mat33(1,1,1,1,1,1,1,1,1),b,u,v,0);
    sample(Mat33(real3(-1,2,3)),c,real3(0),u,1);
    sample(Mat33(1),d,u,real3(0),-4);
    for(int i=1;i<=6;++i){
        real x=i*0.125;
        sample(Mat33(x,-4*x,2,1,x,3-x,-x,2,5),Mat33(x,1,2,x-2,0,-x,5+x,3,4),
               real3(-1,x,2*x),real3(x,1.,-2.),x-0.5);
    }
}
CPP
run(){
    local name=$1
    shift
    "$compiler" -std=c++17 -O1 -g0 -ffp-contract=off -ffunction-sections -Wl,--gc-sections \
        -I"$root/src" -I"$build" -isystem "$eigen" -include "$tmp/select.h" "$@" \
        "$tmp/check.cpp" "$math/matrix.cpp" "$math/real3.cpp" -o "$tmp/$name"
    "$tmp/$name" > "$tmp/$name.csv"
}
run scalar
if grep -qw avx /proc/cpuinfo 2>/dev/null; then
    run avx -DTEST_AVX -mavx
    python3 - "$tmp/scalar.csv" "$tmp/avx.csv" <<'PY'
import math, sys
def values(path):
    with open(path) as src:
        return [[float(x) for x in row.split(",")] for row in src]
a,b = map(values,sys.argv[1:])
if len(a)!=len(b): raise ValueError("row count differs")
for i,(x,y) in enumerate(zip(a,b)):
    if len(x)!=len(y): raise ValueError("column count differs")
    for j,(s,t) in enumerate(zip(x,y)):
        if not math.isclose(s,t,rel_tol=1e-13,abs_tol=1e-13):
            raise ValueError((i,j,s,t))
print("Chrono scalar and AVX agree on",len(a),"rows of",len(a[0]),"columns")
PY
else
    echo "AVX unavailable, generated scalar fixtures only" >&2
fi
cp "$tmp/scalar.csv" "$out/cpp.csv"
