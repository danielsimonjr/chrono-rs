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
#include "chrono/core/ChQuaternion.h"
#include <cmath>
#include <iomanip>
#include <iostream>
#include <random>
#include <stdexcept>
#include "sweep-distance.h"

struct Motion {
    Face local;
    ChVector3d origin, travel, spin;
    ChQuaterniond rotation;

    Face at(double t) const {
        ChQuaterniond dq;
        dq.SetFromAngleAxis(spin.Length()*t,spin.GetNormalized());
        auto result = local;
        for (auto& p : result)
            p = origin + travel*t + dq.Rotate(rotation.Rotate(p));
        return result;
    }

    double rotational_speed() const {
        double radius=0;
        for (const auto& p : local)
            radius=std::max(radius,p.Length());
        return radius*spin.Length();
    }
};

// Advance by a fraction of gap / maximum relative speed, so a narrow
// passage cannot be skipped. Once the gap is tiny require actual overlap
// within 1e-12 of the last separated time before accepting a hit.
double first(const Motion& a, const Motion& b, double radius) {
    const double bound = (b.travel-a.travel).Length()+a.rotational_speed()+b.rotational_speed();
    auto gap = [&](double t){ return distance(a.at(t),b.at(t))-radius; };
    double t=0.;
    for (int i=0; i<50000; ++i) {
        const double g=gap(t);
        if (g<=0.) return t;
        if (g>bound*(1.-t)) return -1.;
        const double step=.9*g/bound;
        if (step<1e-13) {
            double hi=std::min(1., t+1e-12);
            if (gap(hi)<=0.) {
                for (int j=0;j<20;++j) {
                    const double mid=(hi+t)*.5;
                    if (gap(mid)>0.) t=mid; else hi=mid;
                }
                return hi;
            }
        }
        if (t+step==t) break;
        t+=step;
    }
    throw std::runtime_error("inconclusive reference motion");
}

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
