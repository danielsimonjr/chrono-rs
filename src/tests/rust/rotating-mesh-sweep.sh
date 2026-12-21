#!/usr/bin/env bash
# bash rotating-mesh-sweep.sh BUILD OUT
# Independent time search with Chrono_core static closest-feature queries.
# CSV: two local patches (4 xyz each with faces 012,132), two initial frames (xyz,wxyz),
# two displacements, two world spins, two radii, first time and face IDs (-1 on miss).
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/rotating-mesh-sweep.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <random>
#include "sweep-motion.h"

int main() {
    std::cout << std::setprecision(17);
    std::mt19937 rng(248);
    auto draw = [&]() { return (int(rng()%513)-256)/256.; };
    auto direction = [&]() { return ChVector3d{draw(),draw(),draw()}; };
    auto motion = [&](bool upper,int trial) {
        Motion m;
        m.local = {ChVector3d(-.5,-.25,draw()/4),ChVector3d(.75,-.25,draw()/4),ChVector3d(-.5,.75,draw()/4)};
        m.origin = {draw()/4,draw()/4,upper?2.:0.};
        m.travel = {draw(),draw(),upper?-4.:draw()/2};
        m.spin = direction()*(trial%4==0?16.:4.);
        auto axis=direction();
        m.rotation.SetFromAngleAxis(draw()*2.,axis.GetNormalized());
        return m;
    };
    auto print=[](const ChVector3d& p){ std::cout<<p.x()<<','<<p.y()<<','<<p.z()<<','; };
    for (int trial=0; trial<96;) {
        const Motion a=motion(false,trial), b=motion(true,trial);
        const double ra=(trial%3)/32., rb=3./32.;
        const ChVector3d pa(.75,.75,draw()/4), pb(.75,.75,draw()/4);
        auto second = [](Motion m, ChVector3d fourth) {
            m.local = {m.local[1],fourth,m.local[2]};
            return m;
        };
        double earliest=2., next=2.;
        int ia=-1, ib=-1;
        for (int i=0; i<2; ++i) for (int j=0; j<2; ++j) {
            const double t=first(i?second(a,pa):a,j?second(b,pb):b,ra+rb);
            if (t<0.) continue;
            if (t<earliest) {
                next=earliest;
                earliest=t;
                ia=i;
                ib=j;
            } else next=std::min(t,next);
        }
        // Separate analytical tests cover simultaneous contacts. Avoid
        // assigning a face ID based on numerical noise in the reference.
        if (ia>=0 && next-earliest<1e-8) continue;
        for (const auto& p : a.local) print(p);
        print(pa);
        for (const auto& p : b.local) print(p);
        print(pb);
        for (auto m : {a,b}) {
            print(m.origin);
            const auto& q=m.rotation;
            std::cout<<q.e0()<<','<<q.e1()<<','<<q.e2()<<','<<q.e3()<<',';
        }
        print(a.travel); print(b.travel);
        print(a.spin); print(b.spin);
        std::cout<<ra<<','<<rb<<','<<(ia<0?-1.:earliest)<<','<<ia<<','<<ib<<'\n';
        ++trial;
    }
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$(dirname "$0")" -I"$root/src" -I"$build" -isystem "$eigen" \
    "$tmp/reference.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/rotating-mesh-sweep.csv"
