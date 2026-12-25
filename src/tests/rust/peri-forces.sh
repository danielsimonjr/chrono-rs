#!/usr/bin/env bash
# Usage: bash peri-forces.sh BUILD OUT [chrono_rs.wasm]
# The force on every node and the state of every bond over 24 steps for each
# matter of Chrono::Peridynamics, with fracture. 18 nodes near the points of a
# 3 x 3 x 2 grid of 1 m, moved by up to 0.07 m so that no two bonds are alike;
# node i has the volume 1 + 0.05 i m3 and the mass 1 + 0.1 i kg, horizon 1.5 m,
# collision radius 0.02 m; nodes 0 and 5 are fixed. ChSystemNSC with Bullet,
# PSOR and EULER_IMPLICIT_LINEARIZED, gravity (0, 0, -9.81), steps of 1/256 s,
# initial velocity (3 x, -y, 2 z) x 0.1 of the free nodes. The nodes lie in
# one array, so that their address order is their index.
# Scene 0 ChMatterPeriBB, bonds break.
# Scene 1 ChMatterPeriBBimplicit, bonds fracture and break.
# Scene 2 ChMatterPeriSprings (no fracture in the class).
# Scene 3 ChMatterPeriSpringsBreakable on nine pairs of nodes, 1 m apart, each
#   pair 5 m from the next: a break zeroes the forces of its nodes in the order
#   of the hash map (ChMatterPeriSprings.cpp:62-63), which one spring per node
#   does not see.
# Scene 4 ChMatterPeriLinearElastic. The class never breaks a bond
#   (max_stretch is not read), so this file takes the bonds beyond the stretch
#   0.004 at the start of a step out of the map after the step; the forces of
#   the damaged network come from the class.
# Scene 5 ChMatterPeriLiquid (no bonds that can break).
# ChMatterPeriSpringsBreakable::ComputeForces and ChMatterPeriBBimplicit::Setup
# erase the broken bonds inside a range loop, which reads freed memory
# (ChMatterPeriSprings.cpp:71, ChMatterPeriBBimplicit.cpp:131): this file
# erases the same bonds between the steps, before these loops meet them.
# Rows of 10 columns (unused ones 0): scene, step, kind, then
# kind 0, one per node, the state after `step` steps: node, position,
#   velocity (3 + 3 values);
# kind 1, one per node: node, is_boundary, F_peridyn at this state, which the
#   class computes in the next step (steps 0 to 23);
# kind 2, one per bond of the map after `step` steps, not for the liquid:
#   a, b, state (0 active, 1 fractured, 2 broken).
# The bonds lie in a map with the node addresses as keys, so the order of the
# sums, and with it the last digits, changes from run to run.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/peri-forces.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/solver/ChSolverPSOR.h"
#include "chrono_peridynamics/ChPeridynamics.h"
#include "chrono_peridynamics/ChMatterPeriBB.h"
#include "chrono_peridynamics/ChMatterPeriBBimplicit.h"
#include "chrono_peridynamics/ChMatterPeriLinearElastic.h"
#include "chrono_peridynamics/ChMatterPeriLiquid.h"
#include "chrono_peridynamics/ChMatterPeriSprings.h"
#include <algorithm>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <vector>
using namespace chrono;
using namespace chrono::peridynamics;
constexpr double dt=1./256.;
constexpr int steps=24;
using Row=std::vector<double>;

void put(int scene,int step,int kind,Row v){
    v.insert(v.begin(),{(double)scene,(double)step,(double)kind});
    if(v.size()>10) throw std::runtime_error("row");
    v.resize(10,0.);
    for(size_t i=0;i<v.size();i++) std::cout<<(i?",":"")<<v[i];
    std::cout<<'\n';
}
void add(Row& r,const ChVector3d& v){r.insert(r.end(),{v.x(),v.y(),v.z()});}
int state(const ChMatterDataPerBondBBimplicit& b){return (int)b.state;}
template<class B> int state(const B& b){return b.broken?2:0;}
int state(const ChMatterDataPerBond&){return 0;}

template<class M> void run(int scene,std::shared_ptr<M> matter,double limit=0){
    constexpr bool pairs=std::is_same_v<M,ChMatterPeriSpringsBreakable>;
    constexpr bool liquid=std::is_same_v<M,ChMatterPeriLiquid>;
    ChSystemNSC sys;
    std::vector<ChNodePeri> store(18);
    auto cloud=chrono_types::make_shared<ChPeridynamics>();
    auto id=[&](const ChNodePeri* p){return (double)(p-store.data());};
    sys.SetNumThreads(1);
    sys.SetGravitationalAcceleration({0,0,-9.81});
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    auto solver=chrono_types::make_shared<ChSolverPSOR>();
    solver->SetMaxIterations(20000);
    solver->SetTolerance(1e-15);
    sys.SetSolver(solver);
    sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
    sys.Add(cloud);
    cloud->AddMatter(matter);
    for(int i=0;i<18;i++){
        auto& n=store[i];
        ChVector3d p(i%3,i/3%3,i/9);
        if(pairs) p=ChVector3d(i%2,5*(i/2),0);
        p+=ChVector3d(std::sin(1.7*i),std::cos(2.3*i),std::sin(3.1*i+1))*.07;
        n.SetX0(p); n.SetPos(p); n.SetMass(1+.1*i); n.volume=1+.05*i;
        n.is_fluid=false; n.h_rad=1.5; n.coll_rad=.02; n.vol_size=1;
        n.SetFixed(i==0||i==5);
        if(!n.IsFixed()) n.SetPosDt(pairs?ChVector3d((i%2?1:-1)*.05*(i/2+1),.2,.1*(i%2)):ChVector3d(3*p.x(),-p.y(),2*p.z())*.1);
        std::shared_ptr<ChNodePeri> shared(&n,[](ChNodePeri*){});
        cloud->AddNode(shared); matter->AddNode(shared);
    }
    ChPeridynamics::SetupInitialBonds(&sys,cloud);
    auto& bonds=matter->GetMapOfBonds();
    for(int step=0;;step++){
        for(auto& n:store){Row r{id(&n)}; add(r,n.GetPos()); add(r,n.GetPosDt()); put(scene,step,0,r);}
        std::vector<Row> rows;
        if(!liquid) for(auto& [key,b]:bonds) rows.push_back({id(b.nodeA),id(b.nodeB),(double)state(b)});
        std::sort(rows.begin(),rows.end());
        for(auto& r:rows) put(scene,step,2,r);
        for(auto it=bonds.begin();it!=bonds.end();) it=state(it->second)==2?bonds.erase(it):std::next(it);
        if(step==steps) return;
        std::vector<bool> edge;
        for(auto& n:store) edge.push_back(n.is_boundary);
        // The documented break of the linear elastic matter.
        std::vector<std::pair<ChNodePeri*,ChNodePeri*>> beyond;
        if(limit>0) for(auto& [key,b]:bonds){
            double rest=(b.nodeB->GetX0()-b.nodeA->GetX0()).Length();
            if(((b.nodeB->GetPos()-b.nodeA->GetPos()).Length()-rest)/rest>limit) beyond.push_back(key);
        }
        sys.DoStepDynamics(dt);
        for(auto& n:store){Row r{id(&n),(double)edge[(size_t)id(&n)]}; add(r,n.F_peridyn); put(scene,step,1,r);}
        if constexpr(std::is_same_v<M,ChMatterPeriLinearElastic>) for(auto& key:beyond){
            bonds.at(key).broken=true;
            key.first->is_boundary=key.second->is_boundary=true;
        }
    }
}
template<class M> std::shared_ptr<M> make(){return chrono_types::make_shared<M>();}
int main(){
    std::cout<<std::setprecision(17);
    {auto m=make<ChMatterPeriBB>(); m->SetYoungModulus(2e3); m->damping=.002; m->max_stretch=.004; run(0,m);}
    {auto m=make<ChMatterPeriBBimplicit>(); m->SetYoungModulus(2e3); m->damping=.002;
        m->max_stretch_fracture=.004; m->max_stretch_break=.008; run(1,m);}
    {auto m=make<ChMatterPeriSprings>(); m->k=100; m->r=1; run(2,m);}
    {auto m=make<ChMatterPeriSpringsBreakable>(); m->k=100; m->r=1; m->max_stretch=.02; run(3,m);}
    {auto m=make<ChMatterPeriLinearElastic>(); m->SetYoungModulusPoisson(2e3,.3); run(4,m,.004);}
    {auto m=make<ChMatterPeriLiquid>(); m->viscosity=.01; m->pressure_stiffness=.5; m->density=1; run(5,m);}
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -DCH_API_COMPILE_PERIDYNAMICS \
    -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" \
    "$tmp/reference.cpp" "$root/src/chrono_peridynamics/"{ChNodePeri,ChMatterPeriBB,ChMatterPeriBBimplicit,ChMatterPeriLinearElastic,ChMatterPeriLiquid,ChMatterPeriSprings,ChPeridynamics}.cpp \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
OMP_NUM_THREADS=1 "$tmp/reference" > "$out/peri-forces.csv"
if [[ -n ${3:-} ]]; then
    node "$(dirname "$0")/../../../rust/tests/peri_forces.mjs" "$3" "$out/peri-forces.csv"
fi
