#!/usr/bin/env bash
# Usage: THRUST_INCLUDE_DIR=... bash multicore-compact.sh BUILD OUT
# Use the host C++ Thrust backend, no CUDA device required.
set -euo pipefail
root=$(cd "$(dirname "$0")/../../.." && pwd)
build=$(realpath "${1:?provide a configured Chrono tree}")
mkdir -p "${2:?provide an output directory}"
tmp=$(mktemp -d)
trap 'rm -rf -- "$tmp"' EXIT
eigen=${EIGEN3_INCLUDE_DIR:-$(sed -n 's/^EIGEN3_INCLUDE_DIR:[^=]*=//p' "$build/CMakeCache.txt")}
cat >"$tmp/config.h" <<'CPP'
#include <cmath>
#include <cfloat>
#include "chrono/ChConfig.h"
#undef CHRONO_SIMD_ENABLED
#undef CHRONO_OPENMP_ENABLED
#undef CHRONO_TBB_ENABLED
#undef USE_COLLISION_DOUBLE
#define USE_COLLISION_DOUBLE
#undef THRUST_DEVICE_SYSTEM
#define THRUST_DEVICE_SYSTEM THRUST_DEVICE_SYSTEM_CPP
CPP
cat >"$tmp/probe.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <vector>
#include <thrust/scatter.h>
#include "chrono/multicore_math/thrust.h"
using namespace chrono;
static_assert(sizeof(real)==8 && sizeof(uint)==4);
void put(double a){ std::cout << ',' << a; }
void put(vec3 a){ put(a.x); put(a.y); put(a.z); }
void put(uvec3 a){ put(a.x); put(a.y); put(a.z); }
void put(uvec4 a){ put(a.x); put(a.y); put(a.z); put(a.w); }
void put(real2 a){ put(a.x); put(a.y); }
void put(real3 a){ put(a.x); put(a.y); put(a.z); }
void put(quaternion a){ put(a.w); put(a.x); put(a.y); put(a.z); }
void put(SymMat22 a){ put(a.x11); put(a.x21); put(a.x22); }
void put(SymMat33 a){ for(int i=0;i<6;++i) put(a[i]); }
// Integer rows: signed pair and scalar, bounds, unsigned XYZW and XYZ,
// truncation input, run lengths, then one output per operation.
void ints(vec3 a, vec3 b, int s, uvec4 u, uvec3 v, real3 t, uvec3 runs) {
    const vec3 lo(-7,-4,2), hi(4,3,13);
    const uvec3 x{u.x,u.y,u.z};
    std::cout << a.x; put(a.y); put(a.z); put(b); put(s); put(lo); put(hi);
    put(u); put(v); put(t); put(runs);
    put(a-b); put(a-s); put(a+b); put(a+s); put(Clamp(a,lo,hi)); put(Max(a,b)); put(Min(a,b));
    put(_make_uvec3(t)); put(Sort(u)); put(Sort(x)); put(x-v);
    put(double(x<v)); put(double(x>v)); put(double(x==v)); put(nearest_pow(u.x));
    std::vector<int> counts{int(runs.x),int(runs.y),int(runs.z)}, values{a.x,a.y,a.z}, out(6);
    auto end=Thrust_Expand(counts.begin(),counts.end(),values.begin(),out.begin());
    put(double(end-out.begin())); for(auto n:out) put(n);
    std::cout << '\n';
}
// Real rows: quaternion, vector, diagonal, packed symmetric lower triangles, shift.
void compact(quaternion q, real3 v, real3 d, SymMat33 a, SymMat22 b, real shift) {
    std::cout << q.w; put(q.vect()); put(v); put(d); put(a); put(b); put(shift);
    Mat33 m(q); for(int i=0;i<3;++i) put(m.col(i));
    put(DiagMat33(d)*v); put(a-shift); put(b-shift); put(CofactorMatrix(b));
    put(LargestColumnNormalized(b)); put(CofactorMatrix(a)); put(LargestColumnNormalized(a));
    put(Normalize(q)); put(AbsRotate(q,v));
    std::cout << '\n';
}
int main() {
    std::cout << std::setprecision(17);
    ints({1,2,3},{4,-5,6},7,{0,4,2,3},{1,2,3},{0,1.7,2.5},{2,0,1});
    ints({-8,99,-9},{-7,100,-8},-3,{1,2,3,4},{1,2,3},{3.9,2.2,1},{0,0,0});
    ints({100,-7,4},{2,-5,6},0,{3,3,1,1},{3,4,0},{10.99,0,9},{1,3,2});
    ints({0,0,0},{0,0,0},1,{16,88,21,7},{16,88,20},{0,0,0},{0,1,2});
    ints({-90000,90000,42},{5,6,-4},11,{2147483648u,0,3,2},{2147483648u,0,4},{4294967295.,12,0},{1,1,1});
    ints({-42,7,20000001},{0,1,2},-2,{4294967295u,8,2,7},{0,10,2},{17000001.99,0,1},{0,0,4});
    compact({1,0,0,0},{1,2,3},{-1,2,3},{1,2,3,4,5,6},{2,-3,4},1);
    compact({0,0,0,0},{7,-2,5},{1,1,1},{},{},0);
    compact({0.5,0.5,0.5,0.5},{4,-1,0},{1,2,3},{1,0,0,1,0,1},{1,0,1},-2);
    compact({1,2,-3,4},{0.2,3,-5},{-1,3,0},{7,-3,2,1,1,1},{8,-5,2},0.25);
    compact({0.1,0.3,-0.7,1.1},{-4,0.25,3},{1.1,2.7,3.8},{0.5,2,-1,-6.3,0.1,2},{-2.5,1.1,6.4},-0.3);
    compact({1e-20,0,0,0},{4,2,3},{0,-1,0},{1,0,0,-5,0,0},{0,3,0},8);
}
CPP
math=$root/src/chrono/multicore_math
"${CXX:-c++}" -std=c++17 -O1 -ffp-contract=off -I"$root/src" -I"$build" -isystem "$eigen" \
    -isystem "${THRUST_INCLUDE_DIR:-/usr/include}" -include "$tmp/config.h" \
    "$tmp/probe.cpp" "$math"/{real2,real3,real4,vec3,matrix}.cpp -o "$tmp/probe"
"$tmp/probe" >"$2/multicore-compact.csv"
