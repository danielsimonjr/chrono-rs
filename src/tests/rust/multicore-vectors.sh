#!/usr/bin/env bash
# Usage: bash multicore-vectors.sh BUILD OUT. Requires SSE4.1 and AVX2.
# Only the vector translation units are linked. A configured tree supplies
# ChConfig/ChVersion/ChPlatform. Use - for a standalone scalar/SIMD probe.
set -euo pipefail
root=$(cd "$(dirname "$0")/../../.." && pwd)
tmp=$(mktemp -d)
trap 'rm -rf -- "$tmp"' EXIT
build=${1:?provide the build directory or -}
mkdir -p "${2:?provide the output directory}"
if [[ $build == - ]]; then
    build=$tmp
    mkdir -p "$tmp/chrono/core"
    touch "$tmp/chrono/ChConfig.h" "$tmp/chrono/ChVersion.h"
    printf '#define ChApiEXPORT\n#define ChApiIMPORT\n' > "$tmp/chrono/core/ChPlatform.h"
fi
cat > "$tmp/select.h" <<'CPP'
#include <cmath>
#include <cfloat>
#include "chrono/ChConfig.h"
#undef CHRONO_SIMD_ENABLED
#undef USE_COLLISION_DOUBLE
#if DOUBLE
#define USE_COLLISION_DOUBLE
#endif
#if VECTOR
#define CHRONO_SIMD_ENABLED
#undef CHRONO_HAS_AVX
#define CHRONO_HAS_AVX
#undef CHRONO_HAS_SSE
#define CHRONO_HAS_SSE
#undef CHRONO_SSE_4_1
#define CHRONO_SSE_4_1
#endif
#include "chrono/multicore_math/simd.h"
#if defined(USE_AVX) != (VECTOR && DOUBLE) || defined(USE_SSE) != (VECTOR && !DOUBLE)
#error Unexpected Chrono SIMD selection
#endif
CPP
cat > "$tmp/main.cpp" <<'CPP'
#include "chrono/multicore_math/types.h"
#if !VECTOR
#include "chrono/multicore_math/simd_non.h"
#endif
#include <iostream>
#include <iomanip>
using namespace chrono;
void put(real x) { std::cout << ',' << x; }
void put(real2 a) { put(a.x); put(a.y); }
void put(real3 a) { put(a.x); put(a.y); put(a.z); }
void put(real4 a) { put(a.x); put(a.y); put(a.z); put(a.w); }
void put(quaternion q) { put(q.w); put(q.x); put(q.y); put(q.z); }
// [precision, scalar, a4, b4, s, v3, four XYZ rows], VectorOperation::ALL,
// then quaternion broadcast, addition, subtraction and compound subtraction.
void sample(real4 a, real4 b, real s, real3 v) {
    const real3 x(a.x,a.y,a.z), y(b.x,b.y,b.z), z(1,2,-3), w(-4,1,2);
    const real2 p(a.x,a.y), q(b.x,b.y);
    std::cout << sizeof(real)*8 << ',' << !VECTOR;
    put(a); put(b); put(s); put(v); put(x); put(y); put(z); put(w);
    put(a+b); put(a-b); put(a*b); put(a/b);
    put(a+s); put(a-s); put(a*s); put(a/s); put(-a);
    put(Set4(s)); put(static_cast<real3>(a)); put(Dot4(v,x,y,z,w)); put(Round(v));
#if VECTOR
    put(a-real4(y,0));
#else
    put(simd::Sub(a,y));
#endif
    put(p+s); put(p-s); put(x+s); put(x-s); put(s/x);
    put(Min(p,q)); put(Max(p,q)); put(real(x<y)); put(real(x>y));
    put(Max(x,y)); put(Min(x,y)); put(Max(x,s)); put(Min(x,s));
    quaternion r(a.x,a.y,a.z,a.w);
    put(SetQ(s)); put(r+s); put(r-s);
    a-=b; put(a);
    std::cout << '\n';
}
int main() {
    std::cout << std::setprecision(17);
    sample({10,20,30,40},{1,2,3,4},2,{0.5,-0.5,2.5});
    sample({-4,3,-2,1},{-4,-3,2,-1},-3,{-1.5,-2.5,3.5});
    sample({1,2,3,-4},{1,2,4,5},0.25,{0.4999,0.5001,-0.75});
    sample({1,2,3,4},{1,2,3,4},1,{0,-0.0,0.125});
    sample({-0.3,13.125,2.7,0.37},{0.1,0.23,-0.29,1.1},0.3,{-0.375,2.625,5.5});
}
CPP
math=$root/src/chrono/multicore_math
for double in 0 1; do
    for vector in 0 1; do
        "${CXX:-c++}" -std=c++17 -O1 -mavx2 -ffp-contract=off -I"$root/src" -I"$build" \
            -DDOUBLE=$double -DVECTOR=$vector -include "$tmp/select.h" \
            "$tmp/main.cpp" "$math"/real{2,3,4}.cpp -o "$tmp/check"
        "$tmp/check" >> "$tmp/out.csv"
    done
done
cp "$tmp/out.csv" "$2/multicore-vectors.csv"
