#!/usr/bin/env bash
# Usage: bash multicore-vectors.sh BUILD OUT. Requires SSE4.1 and AVX2.
# The archived CSVs use the pre-fix C++ source at 47d2a9b0d1. Run this
# generator at that revision to replay historical compiled_quirks cases.
# Running it at a newer revision measures the corrected operators instead.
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
// The second table begins with [precision, scalar, a,b,c, x3, v3, safe3, limit].
// Record both the compiled Clamp and a cap that only shortens long vectors.
void helpers(real a, real b, real c, real3 x, real3 v, real limit) {
    const real3 safe(-3,2,4);
    std::cout << sizeof(real)*8 << ',' << !VECTOR;
    put(a); put(b); put(c); put(x); put(v); put(safe); put(limit);
    put(Sign(a)); put(Sqr(a)); put(Cube(a)); put(Min(a,b,c)); put(Max(a,b,c));
    put(real(IsZero(a))); put(real(IsEqual(a,b))); put(Lerp(a,b,c));
    real l=a, m=b, n=c;
    Swap(l,m); put(l); put(m);
    l=a; m=b; Sort<real>(l,m,n); put(l); put(m); put(n);
    l=a; m=b; SwapIfGreater(l,m); put(l); put(m);
    put(Clamp(a,b,c)); put(ClampMin(a,b)); put(ClampMax(a,b));
    put(Normalize(real2(x.x,x.y))); put(Normalize(x)); put(Sqrt(Abs(x)));
    put(SafeLength(v)); put(SafeNormalize(v,safe)); put(Max(x)); put(Min(x));
    put(real(IsZero(v))); put(Sign(x)); put(Clamp(x,v,safe));
    put(OrthogonalVector(x)); put(UnitOrthogonalVector(x));
    put(Clamp(x,limit));
    const real len = Length(x);
    put(len > limit ? x*(limit/len) : x);
    ClampValue(a,b,c); put(a);
    std::cout << '\n';
}
int main() {
    std::cout << std::setprecision(17);
    sample({10,20,30,40},{1,2,3,4},2,{0.5,-0.5,2.5});
    sample({-4,3,-2,1},{-4,-3,2,-1},-3,{-1.5,-2.5,3.5});
    sample({1,2,3,-4},{1,2,4,5},0.25,{0.4999,0.5001,-0.75});
    sample({1,2,3,4},{1,2,3,4},1,{0,-0.0,0.125});
    sample({-0.3,13.125,2.7,0.37},{0.1,0.23,-0.29,1.1},0.3,{-0.375,2.625,5.5});
    const real eps = CH_REAL_EPSILON;
    helpers(1,4,-2,{2,0,0},{0,0,0},4);
    helpers(-3,-2,-1,{0.5,0,0},{eps,0,0},0.25);
    helpers(0,0,0,{3,4,-12},{eps/2,0,0},0);
    helpers(eps,0,0.25,{-1,-2,-3},{2,-4,1},3);
    helpers(-eps/2,0,2,{1,1,1},{3,4,0},1);
    helpers(2,2+2*eps,0.75,{-0.3,13.125,2.7},{-0.375,2.625,5.5},1.5);
    helpers(2,2+4*eps,1,{1,-0.5,4},{0,-1,-3},5);
}
CPP
math=$root/src/chrono/multicore_math
for double in 0 1; do
    for vector in 0 1; do
        "${CXX:-c++}" -std=c++17 -O1 -mavx2 -ffp-contract=off -I"$root/src" -I"$build" \
            -DDOUBLE=$double -DVECTOR=$vector -include "$tmp/select.h" \
            "$tmp/main.cpp" "$math"/real{2,3,4}.cpp -o "$tmp/check"
        "$tmp/check" > "$tmp/block"
        head -5 "$tmp/block" >> "$tmp/out.csv"
        tail -n +6 "$tmp/block" >> "$tmp/helpers.csv"
    done
done
cp "$tmp/out.csv" "$2/multicore-vectors.csv"
cp "$tmp/helpers.csv" "$2/multicore-helpers.csv"
