#!/usr/bin/env bash
# bash mesh-sweep.sh BUILD OUT
# Independent time search with Chrono_core static closest-feature queries.
# CSV: patch A then B (4×xyz each, faces 012 and 132), travels A then B, radii, fraction and two face IDs (-1 for a miss).
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/mesh-sweep.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/utils/ChUtilsGeometry.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <limits>
#include <random>

#include "sweep-distance.h"

using Patch = std::array<ChVector3d,4>;

// Search each face pair independently. Convexity applies to translating
// triangles but need not hold for a whole nonplanar patch.
double hit(Face a, Face b, ChVector3d va, ChVector3d vb, double radius) {
    auto gap = [&](double t) {
        Face p=a, q=b;
        for (auto& x : p) x+=va*t;
        for (auto& x : q) x+=vb*t;
        return distance(p,q)-radius;
    };
    if (gap(0)<=0) return 0;
    double lo=0, hi=1;
    for (int i=0; i<80; ++i) {
        double x=(2*lo+hi)/3, y=(lo+2*hi)/3;
        if (gap(x)<gap(y)) hi=y; else lo=x;
    }
    if (gap(hi)>0) return 2;
    lo=0;
    for (int i=0; i<64; ++i) {
        double mid=(lo+hi)/2;
        if (gap(mid)>0) lo=mid; else hi=mid;
    }
    return hi;
}

int main() {
    std::cout << std::setprecision(17);
    std::mt19937 random(246);
    auto draw = [&]() { return (int(random()%513)-256)/256.; };
    auto patch = [&](double z) {
        Patch result;
        for (int i=0; i<4; ++i)
            result[i] = {(i%2-.5)+draw()/8,(i/2-.5)+draw()/8,z+draw()/4};
        return result;
    };
    auto face = [](const Patch& p,int i) {
        return i==0 ? Face{p[0],p[1],p[2]} : Face{p[1],p[3],p[2]};
    };
    for (int trial=0; trial<96;) {
        auto a=patch(0), b=patch(2);
        ChVector3d va{draw(),draw(),draw()/2}, vb{draw()*2,draw()*2,-4.};
        double ra=(trial%3)/32., rb=3./32.;
        double best=2, runner=2;
        int ia=-1, ib=-1;
        for (int i=0; i<2; ++i) for (int j=0; j<2; ++j) {
            double t=hit(face(a,i),face(b,j),va,vb,ra+rb);
            if (t<best) {
                runner=best;
                best=t;
                ia=i;
                ib=j;
            } else runner=std::min(runner,t);
        }
        // The oracle bisects each pair separately. Check true shared-feature
        // ties with exact binary examples instead of noisy bisection ranks.
        if (best<=1 && runner-best<1e-8) continue;
        auto print=[](ChVector3d p){ std::cout<<p.x()<<','<<p.y()<<','<<p.z()<<','; };
        for (auto p : a) print(p);
        for (auto p : b) print(p);
        print(va);
        print(vb);
        std::cout<<ra<<','<<rb<<','<<(best<=1?best:-1)<<','<<ia<<','<<ib<<'\n';
        ++trial;
    }
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$(dirname "$0")" -I"$root/src" -I"$build" -isystem "$eigen" \
    "$tmp/reference.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/mesh-sweep.csv"
