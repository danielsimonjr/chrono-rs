#!/usr/bin/env bash
# bash rotating-sweep.sh BUILD OUT
# Independent time search with Chrono_core static closest-feature queries.
# CSV: two local triangles (3 xyz each), two initial frames (xyz,wxyz),
# two displacements, two world spins, two radii, first time or -1 on a miss.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/rotating-sweep.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <random>
#include "sweep-motion.h"

int main() {
    std::cout << std::setprecision(17);
    std::mt19937 rng(247);
    auto draw = [&]() { return (int(rng()%513)-256)/256.; };
    auto direction = [&]() { return ChVector3d{draw(),draw(),draw()}; };
    auto motion = [&](bool upper,int trial) {
        Motion m;
        m.local = {ChVector3d(-.5,-.25,draw()/4),ChVector3d(.75,-.25,draw()/4),ChVector3d(0,.75,draw()/4)};
        m.origin = {draw()/4,draw()/4,upper?2.:0.};
        m.travel = {draw(),draw(),upper?-4.:draw()/2};
        m.spin = direction()*(trial%4==0?16.:4.);
        auto axis=direction();
        m.rotation.SetFromAngleAxis(draw()*2.,axis.GetNormalized());
        return m;
    };
    auto print=[](const ChVector3d& p){ std::cout<<p.x()<<','<<p.y()<<','<<p.z()<<','; };
    for (int trial=0; trial<96; ++trial) {
        const Motion a=motion(false,trial), b=motion(true,trial);
        const double ra=(trial%3)/32., rb=3./32.;
        for (auto m : {a,b})
            for (const auto& p : m.local) print(p);
        for (auto m : {a,b}) {
            print(m.origin);
            const auto& q=m.rotation;
            std::cout<<q.e0()<<','<<q.e1()<<','<<q.e2()<<','<<q.e3()<<',';
        }
        print(a.travel); print(b.travel);
        print(a.spin); print(b.spin);
        std::cout<<ra<<','<<rb<<','<<first(a,b,ra+rb)<<'\n';
    }
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$(dirname "$0")" -I"$root/src" -I"$build" -isystem "$eigen" \
    "$tmp/reference.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/rotating-sweep.csv"
