#!/usr/bin/env bash
# Usage: bash peri-defaults.sh BUILD OUT [chrono_rs.wasm]
# The constructor values and the scalar functions of the Chrono::Peridynamics
# classes. Rows of 9 columns (unused ones 0), by the first column:
# 0 ChNodePeri: volume, horizon radius, collision radius, volume size, mass,
#   the flags is_requiring_bonds + 2 is_boundary + 4 is_fluid +
#   8 is_colliding, IsRequiringCollision();
# 1 ChMatterPeriBB: k_bulk, damping, max_stretch, F_density of a new bond,
#   broken;
# 2 ChMatterPeriBBimplicit: k_bulk, damping, max_stretch_fracture,
#   max_stretch_break, force_density_val of a new bond, state;
# 3 ChMatterPeriLinearElastic: k_bulk, G, r_bulk, max_stretch, F_per_bond,
#   broken, m, theta of a new bond and node;
# 4 ChMatterPeriLiquid: viscosity, pressure_stiffness, density;
# 5 ChMatterPeriSprings: k, r; 6 ChMatterPeriSpringsBreakable: k, r,
#   max_stretch, broken;
# 7 SetYoungModulus: E, k_bulk of ChMatterPeriBB and ChMatterPeriBBimplicit;
# 8 SetYoungModulusPoisson: E, nu, k_bulk, G;
# 9 SetYoungModulusShearModulus: E, G given, k_bulk, G;
# 10 VolumeCorrection: distance, horizon, volume size, the values of
#   ChMatterPeriBB and ChMatterPeriBBimplicit;
# 11 InfluenceFunction: distance, horizon, value;
# 12 IsRequiringCollision(): flags as in row 0, value.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/peri-defaults.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono_peridynamics/ChPeridynamics.h"
#include "chrono_peridynamics/ChMatterPeriBB.h"
#include "chrono_peridynamics/ChMatterPeriBBimplicit.h"
#include "chrono_peridynamics/ChMatterPeriLinearElastic.h"
#include "chrono_peridynamics/ChMatterPeriLiquid.h"
#include "chrono_peridynamics/ChMatterPeriSprings.h"
#include <iomanip>
#include <iostream>
#include <vector>
using namespace chrono;
using namespace chrono::peridynamics;
void put(std::vector<double> v){
    v.resize(9,0.);
    for(size_t i=0;i<v.size();i++) std::cout<<(i?",":"")<<v[i];
    std::cout<<'\n';
}
int main(){
    std::cout<<std::setprecision(17);
    ChNodePeri n;
    auto flags=[](ChNodePeri& p){return p.is_requiring_bonds+2.*p.is_boundary+4.*p.is_fluid+8.*p.is_colliding;};
    put({0,n.volume,n.GetHorizonRadius(),n.GetCollisionRadius(),n.GetVolumeSize(),n.GetMass(),flags(n),
        (double)n.IsRequiringCollision()});
    ChMatterPeriBB bb; ChMatterDataPerBondBB bbb;
    put({1,bb.k_bulk,bb.damping,bb.max_stretch,bbb.F_density,(double)bbb.broken});
    ChMatterPeriBBimplicit im; ChMatterDataPerBondBBimplicit imb;
    put({2,im.k_bulk,im.damping,im.max_stretch_fracture,im.max_stretch_break,imb.force_density_val,(double)imb.state});
    ChMatterPeriLinearElastic le; ChMatterDataPerBondLinearElastic leb; ChMatterDataPerNodeLinearElastic len;
    put({3,le.k_bulk,le.G,le.r_bulk,le.max_stretch,leb.F_per_bond,(double)leb.broken,len.m,len.theta});
    ChMatterPeriLiquid li;
    put({4,li.viscosity,li.pressure_stiffness,li.density});
    ChMatterPeriSprings sp;
    put({5,sp.k,sp.r});
    ChMatterPeriSpringsBreakable br; ChMatterDataPerBondBreakable brb;
    put({6,br.k,br.r,br.max_stretch,(double)brb.broken});
    for(double e:{1.,150.,3e9,7.1e10}){
        bb.SetYoungModulus(e); im.SetYoungModulus(e); put({7,e,bb.k_bulk,im.k_bulk});
    }
    for(auto [e,nu]:std::vector<std::pair<double,double>>{{225,.125},{2e4,.3},{3e9,.25},{1e6,-.5},{1e6,.49}}){
        le.SetYoungModulusPoisson(e,nu); put({8,e,nu,le.k_bulk,le.G});
    }
    for(auto [e,g]:std::vector<std::pair<double,double>>{{225,100},{2e4,8e3},{3e9,1.2e9},{1e6,9e5}}){
        le.SetYoungModulusShearModulus(e,g); put({9,e,g,le.k_bulk,le.G});
    }
    // Below, at and between the ends of the ramp, at and beyond the horizon.
    for(auto [h,v]:std::vector<std::pair<double,double>>{{1.5,.5},{.15,.1},{1.6e-6,.01}})
        for(double f:{0.,.25,2./3.,.8,.9,.99,1.,1.5})
            put({10,f*h,h,v,bb.VolumeCorrection(f*h,h,v),im.VolumeCorrection(f*h,h,v)});
    for(double h:{1.5,.15}) for(double f:{.1,.5,1.,1.25}) put({11,f*h,h,le.InfluenceFunction(f*h,h)});
    for(int k=0;k<16;k++){
        n.is_requiring_bonds=k&1; n.is_boundary=k&2; n.is_fluid=k&4; n.is_colliding=k&8;
        put({12,flags(n),(double)n.IsRequiringCollision()});
    }
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -DCH_API_COMPILE_PERIDYNAMICS \
    -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" \
    "$tmp/reference.cpp" "$root/src/chrono_peridynamics/"{ChNodePeri,ChMatterPeriBB,ChMatterPeriBBimplicit,ChMatterPeriLinearElastic,ChMatterPeriLiquid,ChMatterPeriSprings,ChPeridynamics}.cpp \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/peri-defaults.csv"
if [[ -n ${3:-} ]]; then
    node "$(dirname "$0")/../../../rust/tests/peri_defaults.mjs" "$3" "$out/peri-defaults.csv"
fi
