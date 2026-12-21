#!/usr/bin/env bash
# bash triangle-sweep.sh BUILD OUT
# Independent time search with Chrono_core static closest-feature queries.
# CSV: triangle A then B (3×xyz each), travels A then B, radii, fraction (-1 miss).
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/triangle-sweep.XXXXXXXX")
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

int main() {
    std::cout << std::setprecision(17);
    std::mt19937 random(2014);
    auto draw = [&]() { return (int(random()%513)-256)/256.; };
    for (int trial=0; trial<128; ++trial) {
        Face a,b;
        for (auto& p : a) p = {draw(),draw(),draw()/2};
        for (auto& p : b) p = {draw(),draw(),2+draw()/2};
        ChVector3d va{draw()/2,draw()/2,draw()/2}, vb{draw(),draw(),-4.};
        double ra = (trial%3)/32., rb=3./32.;
        auto gap = [&](double t) {
            Face p=a, q=b;
            for (auto& x : p) x+=va*t;
            for (auto& x : q) x+=vb*t;
            return distance(p,q)-ra-rb;
        };
        // Distance between translating convex sets is convex in time.
        // Find an interior overlap and bisect backwards to first touch.
        double lo=0,hi=1,time=-1;
        for (int i=0; i<90; ++i) {
            double x=(2*lo+hi)/3, y=(lo+2*hi)/3;
            if (gap(x)<gap(y)) hi=y; else lo=x;
        }
        if (gap(hi)<=0) {
            lo=0;
            for (int i=0; i<64; ++i) {
                double mid=(lo+hi)/2;
                if (gap(mid)>0) lo=mid; else hi=mid;
            }
            time=hi;
        }
        auto print=[](ChVector3d p){ std::cout<<p.x()<<','<<p.y()<<','<<p.z()<<','; };
        for (auto p : a) print(p);
        for (auto p : b) print(p);
        print(va);
        print(vb);
        std::cout<<ra<<','<<rb<<','<<time<<'\n';
    }
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$(dirname "$0")" -I"$root/src" -I"$build" -isystem "$eigen" \
    "$tmp/reference.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/triangle-sweep.csv"
