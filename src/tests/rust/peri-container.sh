#!/usr/bin/env bash
# Usage: bash peri-container.sh BUILD OUT [chrono_rs.wasm]
# Counts of ChPeridynamics and ChMatterPeri::RemoveNode on a cloud of
# 3 x 3 x 2 nodes 1 m apart (horizon 1.5 m, collision radius 0.1 m, volume
# 1 m3, mass 1 kg; nodes 0 and 5 fixed, nodes 2, 4 and 15 boundary but in the
# liquid) in a ChSystemNSC with Bullet, PSOR and EULER_IMPLICIT_LINEARIZED,
# gravity (0, 0, -9.81), eight steps of 1/256 s, initial velocity
# (3 x, -y, 2 z) x 0.1 of the free nodes. The nodes lie in one array, so that
# their address order is their index.
# Scene 0 ChMatterPeriBB, 1 ChMatterPeriBBimplicit, 2 ChMatterPeriLiquid,
# 3 ChMatterPeriLinearElastic.
# Scene 4: ChMatterPeriBB with nodes 4 and 7 removed from the matter before
# SetupInitialBonds.
# Scenes 5 to 7: node 7 removed from the matter after step 4: ChMatterPeriBB,
# ChMatterPeriSprings and ChMatterPeriBBimplicit. RemoveNode leaves the bonds
# of the node (ChMatterPeridynamics.h:225), and nothing resets its force and
# volume accumulators any more. With ChMatterPeriLinearElastic or
# ChMatterPeriLiquid the second step after it crashes: ComputeForces enters the node
# again without its pointer (ChMatterPeriLinearElastic.cpp:87,
# ChMatterPeriLiquid.cpp:40), which ComputeForcesReset dereferences.
# Scene 8: as scene 5 with max_stretch 0.002, so bonds break before and after
# the removal, those of node 7 included.
# A removal before step 1 has no defined result: the ChNodePeri constructor
# leaves vol_accumulator uninitialized (ChNodePeri.cpp:27).
# Rows of 11 columns (unused ones 0): scene, step, kind, then
# kind 0: GetNnodes, GetNumCoordsPosLevel, GetNumConstraints,
#   GetNproximities, bonds in the map, GetNnodes of the matter;
# kind 1, one per node: node, position, velocity, x of F_peridyn;
# kind 2, one per bond of the map at step 0: a, b.
# The bonds lie in a map with the node addresses as keys, so the order of the
# sums, and with it the last digits, changes from run to run: two runs differ
# by at most about 1e-14.
# The counts of step k come from the search at the start of that step, those
# of step 0 from SetupInitialBonds.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/peri-container.XXXXXXXX")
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
using Row=std::vector<double>;

void put(int scene,int step,int kind,Row v){
    v.insert(v.begin(),{(double)scene,(double)step,(double)kind});
    if(v.size()>11) throw std::runtime_error("row");
    v.resize(11,0.);
    for(size_t i=0;i<v.size();i++) std::cout<<(i?",":"")<<v[i];
    std::cout<<'\n';
}
void add(Row& r,const ChVector3d& v){r.insert(r.end(),{v.x(),v.y(),v.z()});}
template<class M> struct Scene {
    ChSystemNSC sys;
    std::vector<ChNodePeri> store{18};
    std::shared_ptr<ChPeridynamics> cloud=chrono_types::make_shared<ChPeridynamics>();
    std::shared_ptr<M> matter=chrono_types::make_shared<M>();
    int id(const ChNodePeri* p){return (int)(p-store.data());}
    void start(bool early){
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
            n.SetX0(p); n.SetPos(p); n.SetMass(1.); n.volume=1;
            n.is_fluid=false; n.h_rad=1.5; n.coll_rad=.1; n.vol_size=1;
            n.is_boundary=(i==2||i==4||i==15)&&!std::is_same_v<M,ChMatterPeriLiquid>;
            n.SetFixed(i==0||i==5);
            if(!n.IsFixed()) n.SetPosDt(ChVector3d(3*p.x(),-p.y(),2*p.z())*.1);
            cloud->AddNode(share(i)); matter->AddNode(share(i));
        }
        if(early) for(int i:{4,7}) if(!matter->RemoveNode(share(i))) throw std::runtime_error("remove");
        ChPeridynamics::SetupInitialBonds(&sys,cloud);
    }
    std::shared_ptr<ChNodePeri> share(int i){return std::shared_ptr<ChNodePeri>(&store[i],[](ChNodePeri*){});}
    void run(int scene,bool late){
        for(int step=0;step<=8;step++){
            if(step==5&&late) matter->RemoveNode(share(7));
            if(step) sys.DoStepDynamics(dt);
            put(scene,step,0,{(double)cloud->GetNnodes(),(double)cloud->GetNumCoordsPosLevel(),
                (double)cloud->GetNumConstraints(),(double)cloud->GetNproximities(),(double)matter->GetNbonds(),
                (double)matter->GetNnodes()});
            for(int i=0;i<18;i++){
                Row r{(double)i}; add(r,store[i].GetPos()); add(r,store[i].GetPosDt());
                r.push_back(store[i].F_peridyn.x());
                put(scene,step,1,r);
            }
            if(step==0){
                std::vector<Row> rows;
                for(auto& [key,b]:matter->GetMapOfBonds()) rows.push_back({(double)id(b.nodeA),(double)id(b.nodeB)});
                std::sort(rows.begin(),rows.end());
                for(auto& r:rows) put(scene,step,2,r);
            }
        }
    }
};
int main(){
    std::cout<<std::setprecision(17);
    auto brittle=[](auto& s){s.matter->SetYoungModulus(2e3); s.matter->damping=.002;};
    auto linear=[](auto& s){s.matter->SetYoungModulusPoisson(2e3,.3);};
    {Scene<ChMatterPeriBB> s; brittle(s); s.start(false); s.run(0,false);}
    {Scene<ChMatterPeriBBimplicit> s; brittle(s); s.start(false); s.run(1,false);}
    {Scene<ChMatterPeriLiquid> s; s.matter->viscosity=.01; s.matter->pressure_stiffness=.5; s.matter->density=1;
        s.start(false); s.run(2,false);}
    {Scene<ChMatterPeriLinearElastic> s; linear(s); s.start(false); s.run(3,false);}
    {Scene<ChMatterPeriBB> s; brittle(s); s.start(true); s.run(4,false);}
    {Scene<ChMatterPeriBB> s; brittle(s); s.start(false); s.run(5,true);}
    {Scene<ChMatterPeriSprings> s; s.matter->k=100; s.matter->r=1; s.start(false); s.run(6,true);}
    {Scene<ChMatterPeriBBimplicit> s; brittle(s); s.start(false); s.run(7,true);}
    {Scene<ChMatterPeriBB> s; brittle(s); s.matter->max_stretch=.002; s.start(false); s.run(8,true);}
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -DCH_API_COMPILE_PERIDYNAMICS \
    -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" \
    "$tmp/reference.cpp" "$root/src/chrono_peridynamics/"{ChNodePeri,ChMatterPeriBB,ChMatterPeriBBimplicit,ChMatterPeriLinearElastic,ChMatterPeriLiquid,ChMatterPeriSprings,ChPeridynamics}.cpp \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
OMP_NUM_THREADS=1 "$tmp/reference" > "$out/peri-container.csv"
if [[ -n ${3:-} ]]; then
    node "$(dirname "$0")/../../../rust/tests/peri_container.mjs" "$3" "$out/peri-container.csv"
fi
