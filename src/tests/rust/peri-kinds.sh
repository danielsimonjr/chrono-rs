#!/usr/bin/env bash
# Usage: bash peri-kinds.sh BUILD OUT [chrono_rs.wasm]
# Matters of different kinds in one ChPeridynamics: the real
# ChMatterPeriLinearElastic, ChMatterPeriSprings,
# ChMatterPeriSpringsBreakable, ChMatterPeriLiquid and ChMatterPeriBB, in a
# ChSystemNSC with Bullet collision and PSOR, steps of 1/128 s. Boundary
# flags are cleared before the collision models exist, so every node has a
# point shape and no contact acts (point-point pairs get the empty
# algorithm, ChCollisionSystemBullet.cpp:92); the generator stops if one
# appears.
# Scene 0: the layered FillBox of a 3 x 1 x 1 m box (spacing 0.5, density
# 800, horizon factor 2.1, collision factor 0.375) with a linear elastic
# layer (E 2e4 Pa, Poisson 0.25, 1.25 m) and a bond-based one (E 5e4 Pa,
# damping 0.002 s, stretch limit 0.05, 2 m), gravity (0, -9.81, 0) and an
# initial velocity 0.4 x along x; 50 steps.
# Scene 1: the same box with plain springs (k 2000 N/m, r 30 N s/m) and
# breakable springs (k 3000, r 20, stretch limit 0.5, none breaks); 50 steps.
# Scene 2: three nodes on x 0.5 m apart, node 0 and 1 in plain springs
# (k 200, r 3), node 1 and 2 in breakable springs (k 300, r 2, stretch limit
# 0.01), node 2 at 0.5 m/s and node 0 at -0.2 m/s: the breakable spring
# breaks and zeroes the force of node 1, which the plain springs before it
# had loaded (ChMatterPeriSprings.cpp:62-63). The run stops at that step:
# at the next one ComputeForces erases the broken bond inside its range
# loop (ChMatterPeriSprings.cpp:71) and the program crashes.
# Scene 3: a liquid FillBox of 1 x 0.75 x 0.75 m (spacing 0.25, density
# 1000, horizon factor 2.5, viscosity 0.01, pressure stiffness 100) beside
# a bond-based box of 1 x 0.5 x 0.5 m 3 m away (E 3e3, damping 0.001, no
# fracture), gravity (0, -9.81, 0), velocities -0.3 y and 0.2 x; 40 steps.
# Scene 4: the layered box of scene 0 with three layers of 1 m: bond-based
# (as scene 0), linear elastic and plain springs; the interfaces are at 1,
# 2 and 2 m (ChPeridynamics.cpp:294); 50 steps.
# Rows: scene, step, matter count, the intact bonds of each matter (0 for a
# liquid), node count, then xyz and vxyz of each node; the rows of step 0
# end with the rank of each node address, which orders the endpoints of a
# bond (ChMatterPeridynamics.h:246) and so the viscous term of the liquid.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/peri-kinds.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/solver/ChSolverPSOR.h"
#include "chrono_peridynamics/ChPeridynamics.h"
#include "chrono_peridynamics/ChMatterPeriBB.h"
#include "chrono_peridynamics/ChMatterPeriLinearElastic.h"
#include "chrono_peridynamics/ChMatterPeriLiquid.h"
#include "chrono_peridynamics/ChMatterPeriSprings.h"
#include <functional>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <vector>
using namespace chrono;
using namespace chrono::peridynamics;
constexpr double dt=1./128.;

template<class M> int alive_flag(M& m){int n=0; for(auto& [k,b]:m.GetMapOfBonds()) n+=!b.broken; return n;}

void run(int scene) {
    ChSystemNSC sys;
    sys.SetNumThreads(1);
    const bool gravity=scene==0 || scene==3 || scene==4;
    sys.SetGravitationalAcceleration(gravity ? ChVector3d(0,-9.81,0) : VNULL);
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    auto solver=chrono_types::make_shared<ChSolverPSOR>();
    solver->SetMaxIterations(100);
    solver->SetTolerance(1e-12);
    sys.SetSolver(solver);
    auto cloud=chrono_types::make_shared<ChPeridynamics>();
    sys.Add(cloud);
    std::vector<std::function<int()>> alive;
    auto bb=[&](double e,double damping,double limit){
        auto m=chrono_types::make_shared<ChMatterPeriBB>();
        m->SetYoungModulus(e); m->damping=damping; m->max_stretch=limit;
        cloud->AddMatter(m); alive.push_back([m]{return alive_flag(*m);});
        return m;
    };
    auto linear=[&](double e,double nu){
        auto m=chrono_types::make_shared<ChMatterPeriLinearElastic>();
        m->SetYoungModulusPoisson(e,nu);
        cloud->AddMatter(m); alive.push_back([m]{return (int)m->GetNbonds();});
        return m;
    };
    auto springs=[&](double k,double r){
        auto m=chrono_types::make_shared<ChMatterPeriSprings>();
        m->k=k; m->r=r;
        cloud->AddMatter(m); alive.push_back([m]{return (int)m->GetNbonds();});
        return m;
    };
    auto breakable=[&](double k,double r,double limit){
        auto m=chrono_types::make_shared<ChMatterPeriSpringsBreakable>();
        m->k=k; m->r=r; m->max_stretch=limit;
        cloud->AddMatter(m); alive.push_back([m]{return alive_flag(*m);});
        return m;
    };
    int steps=50;
    if(scene==0){
        auto a=linear(2e4,.25); auto b=bb(5e4,.002,.05);
        cloud->FillBox({{a,1.25},{b,2.0}},ChVector3d(3,1,1),.5,800.,CSYSNORM,2.1,.375,0.);
    } else if(scene==1){
        auto a=springs(2000,30); auto b=breakable(3000,20,.5);
        cloud->FillBox({{a,1.25},{b,2.0}},ChVector3d(3,1,1),.5,800.,CSYSNORM,2.1,.375,0.);
    } else if(scene==2){
        auto a=springs(200,3); auto b=breakable(300,2,.01);
        std::vector<ChVector3d> first{{0,0,0},{.5,0,0}}, second{{1,0,0}};
        cloud->Fill(a,first,.5,2.,.5,1.2,.3,CSYSNORM);
        cloud->Fill(b,second,.5,1.,.25,1.2,.3,CSYSNORM);
        b->AddNode(cloud->GetNodes()[1]);
    } else if(scene==3){
        auto liquid=chrono_types::make_shared<ChMatterPeriLiquid>();
        liquid->viscosity=.01; liquid->pressure_stiffness=.5; liquid->density=1000;
        cloud->AddMatter(liquid); alive.push_back([]{return 0;});
        auto b=bb(3e3,.001,1e30);
        cloud->FillBox(liquid,ChVector3d(1,.75,.75),.25,1000.,CSYSNORM,2.5,.3,0.);
        cloud->FillBox(b,ChVector3d(1,.5,.5),.25,700.,ChCoordsys<>(ChVector3d(3,0,0)),1.6,.3,0.);
        steps=40;
    } else {
        auto a=bb(5e4,.002,.05); auto b=linear(2e4,.25); auto c=springs(2000,30);
        cloud->FillBox({{a,1.},{b,1.},{c,1.}},ChVector3d(3,1,1),.5,800.,CSYSNORM,2.1,.375,0.);
    }
    const auto& nodes=cloud->GetNodes();
    for(size_t i=0;i<nodes.size();i++){
        auto p=nodes[i];
        p->is_boundary=false;
        ChVector3d x=p->GetPos();
        if(scene==2) p->SetPosDt({i==2 ? .5 : i==0 ? -.2 : 0.,0,0});
        else if(scene==3) p->SetPosDt({.2,-.3,0});
        else p->SetPosDt({.4*x.x(),0,0});
    }
    ChPeridynamics::SetupInitialBonds(&sys,cloud);
    for(int step=0;step<=steps;step++) {
        if(step) sys.DoStepDynamics(dt);
        if(sys.GetNumContacts()) throw std::runtime_error("contact");
        auto emit=[](const ChVector3d& v){std::cout<<','<<v.x()<<','<<v.y()<<','<<v.z();};
        std::cout<<scene<<','<<step<<','<<alive.size();
        for(auto& f:alive) std::cout<<','<<f();
        std::cout<<','<<nodes.size();
        for(auto& p:nodes){emit(p->GetPos());emit(p->GetPosDt());}
        if(!step) for(auto& p:nodes){int r=0; for(auto& q:nodes) r+=q.get()<p.get(); std::cout<<','<<r;}
        std::cout<<'\n';
        if(scene==2 && alive[1]()==0) break;
    }
}
int main(){std::cout<<std::setprecision(17);for(int i=0;i<5;i++)run(i);}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -DCH_API_COMPILE_PERIDYNAMICS \
    -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" \
    "$tmp/reference.cpp" "$root/src/chrono_peridynamics/"{ChNodePeri,ChMatterPeriBB,ChMatterPeriLinearElastic,ChMatterPeriLiquid,ChMatterPeriSprings,ChPeridynamics}.cpp \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
OMP_NUM_THREADS=1 "$tmp/reference" > "$out/peri-kinds.csv"
if [[ -n ${3:-} ]]; then
    node "$(dirname "$0")/../../../rust/tests/peri_kinds.mjs" "$3" "$out/peri-kinds.csv"
fi
