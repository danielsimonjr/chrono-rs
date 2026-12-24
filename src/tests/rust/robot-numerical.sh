#!/usr/bin/env bash
# Usage: bash robot-numerical.sh BUILD OUT. Rows: dof, kind (home/FK/IK), link,
# position XYZ, quaternion WXYZ, then dof angles for FK and IK.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
industrial="$root/src/chrono_models/robot/industrial"
cat > "$out/numerical.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include "IndustrialKinematicsNdofNumerical.h"
using namespace chrono;
using namespace chrono::industrial;

void run(unsigned n, std::vector<ChCoordsysd> frames) {
    const ChCoordsysd base({-0.3,0.2,0.7}, QuatFromAngleY(0.35)*QuatFromAngleZ(-0.4));
    for (auto& p: frames)
        p = base*p;
    const bool fallback = n==1;
    IndustrialKinematicsNdofNumerical arm(frames,1e-8,fallback ? 3 : 20,fallback,24);
    auto emit=[&](int kind, unsigned link, ChCoordsysd p, const ChVectorDynamic<>& q) {
        std::cout << n << ',' << kind << ',' << link << ',' << p.pos.x() << ',' << p.pos.y() << ',' << p.pos.z()
                  << ',' << p.rot.e0() << ',' << p.rot.e1() << ',' << p.rot.e2() << ',' << p.rot.e3();
        if(kind) for(unsigned i=0; i<n; ++i) std::cout << ',' << q(i);
        std::cout << '\n';
    };
    ChVectorDynamic<> q(n),seed(n);
    seed.setZero();
    for(unsigned i=0;i<n;i++)
        q(i)=fallback ? 2.4 : (i%2 ? -1. : 1.)*(0.08+0.02*i);
    if(n==3) seed(1)=-0.25;
    if(n==7) seed(6)=0.195;
    for(unsigned i=0;i<=n;i++) {
        emit(0,i,frames[i],q);
        emit(1,i,arm.GetFK(q,i),q);
    }
    const auto target=arm.GetFK(q);
    const auto solution=arm.GetIK(target,seed);
    if (!solution.allFinite() || (solution-seed).norm()<1e-6)
        throw std::runtime_error("IK failed for "+std::to_string(n));
    emit(2,n,target,solution);
}
int main(){
    std::cout << std::setprecision(17);
    run(1,{CSYSNORM,CSYSNORM});
    run(3,{CSYSNORM,ChCoordsysd(ChVector3d(1.,0.,0.)),ChCoordsysd(ChVector3d(1.5,0.5,0.)),ChCoordsysd(ChVector3d(1.8,0.5,0.))});
    auto x=QuatFromAngleY((CH_PI*0.5));
    auto y=QuatFromAngleX(-(CH_PI*0.5));
    std::vector<ChCoordsysd> frames={CSYSNORM,{VNULL,y},{VNULL,x},{VECT_X,QUNIT},{VECT_Z,y},
                                   {VECT_X+VECT_Y,x},{{1.5,1.,0.2},QUNIT}};
    run(6,frames);
    frames.emplace_back(ChVector3d(1.7,1.2,0.25),QuatFromAngleY(0.3));
    run(7,frames);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -I"$industrial" -isystem "$eigen" "$out/numerical.cpp" \
    "$industrial/IndustrialKinematics.cpp" "$industrial/IndustrialKinematicsNdofNumerical.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/numerical"
"$out/numerical" > "$out/cpp.csv"
