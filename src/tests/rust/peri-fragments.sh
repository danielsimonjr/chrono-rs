#!/usr/bin/env bash
# Usage: bash peri-fragments.sh BUILD OUT [chrono_rs.wasm]
# Exposed ChMatterPeriBB particles separate, strike a fixed floor, collide
# again and rebound. A translated pair and two intact two-node fragments
# exercise closure at a positive gap and simultaneous independent hits.
# Rows: scene, step, intact bond mask (bit 4*i+j for i<j), node count,
# each xyz and vxyz, loaded contact count, then each ordered pair i,j,
# signed gap, unit normal i to j and impulse on j. Floor ID = node count.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/peri-fragments.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChBodyEasy.h"
#include "chrono/solver/ChSolverPSOR.h"
#include "chrono_peridynamics/ChPeridynamics.h"
#include "chrono_peridynamics/ChMatterPeriBB.h"
#include <algorithm>
#include <iostream>
#include <stdexcept>
#include <iomanip>
#include <map>
#include <vector>
using namespace chrono;
using namespace chrono::peridynamics;
constexpr double dt=1./128.;

struct Impact : ChContactContainer::ReportContactCallback {
    std::map<ChContactable*,int> ids;
    struct Hit {int a,b; double gap; ChVector3d normal,impulse;};
    std::map<std::pair<int,int>,Hit> hits;
    bool OnReportContact(const ChVector3d&,const ChVector3d&,const ChMatrix33<>& plane,double gap,double,
        const ChVector3d& force,const ChVector3d&,ChContactable* A,ChContactable* B,int) override {
        if(force.x()==0) return true;
        int i=ids.at(A), j=ids.at(B);
        auto n=plane.GetAxisX(), impulse=(plane*force)*dt;
        if(i>j){std::swap(i,j);n=-n;impulse=-impulse;}
        if(!hits.emplace(std::make_pair(i,j),Hit{i,j,gap,n,impulse}).second)
            throw std::runtime_error("multiple hits");
        return true;
    }
};

void run(int kind) {
    ChSystemNSC sys;
    sys.SetNumThreads(1);
    sys.SetGravitationalAcceleration(VNULL);
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    auto solver=chrono_types::make_shared<ChSolverPSOR>();
    solver->SetMaxIterations(100);
    solver->SetTolerance(1e-12);
    sys.SetSolver(solver);
    sys.SetMaxPenetrationRecoverySpeed(0);
    sys.SetMinBounceSpeed(1./128);
    ChCollisionModel::SetDefaultSuggestedEnvelope(1./128);
    ChCollisionModel::SetDefaultSuggestedMargin(1./256);
    auto surface=chrono_types::make_shared<ChContactMaterialNSC>();
    surface->SetFriction(0.f);
    surface->SetRestitution(.75f);
    auto floor=chrono_types::make_shared<ChBodyEasyBox>(2.,.25,2.,1000.,false,true,surface);
    floor->SetPos({0,-.125,0});
    floor->SetFixed(true);
    sys.Add(floor);
    auto cloud=chrono_types::make_shared<ChPeridynamics>();
    sys.Add(cloud);
    auto material=chrono_types::make_shared<ChMatterPeriBB>();
    material->SetYoungModulus(128.);
    material->damping=0;
    material->max_stretch=.02;
    material->SetContactMaterial(surface);
    cloud->AddMatter(material);
    std::vector<ChVector3d> points;
    for(int i=0;i<(kind==2 ? 2:1);i++) {
        const double x=kind==2 ? (2*i-1)*5./64:0.;
        const double y=.25+(kind==1 ? .00390625:0.);
        points.emplace_back(x,y,0.);
        points.emplace_back(x,y+5./32,0.);
    }
    const auto count=points.size();
    cloud->Fill(material,points,.125,count,count/512.,1.5,.5,CSYSNORM);
    auto record=chrono_types::make_shared<Impact>();
    const auto& nodes=cloud->GetNodes();
    for(size_t i=0;i<count;i++){
        auto p=nodes[i];
        p->is_boundary=true;
        p->SetPosDt({0,i%2 ? -1.:-2.,0});
        record->ids[p.get()]=i;
    }
    record->ids[floor.get()]=count;
    ChPeridynamics::SetupInitialBonds(&sys,cloud);
    for(int step=0;step<=64;step++) {
        record->hits.clear();
        if(step) {
            sys.DoStepDynamics(dt);
            sys.GetContactContainer()->ReportAllContacts(record);
        }
        int alive=0;
        for(auto& [key,bond]:material->GetMapOfBonds()) if(!bond.broken){
            int i=record->ids.at(bond.nodeA),j=record->ids.at(bond.nodeB);
            if(i>j)std::swap(i,j);
            alive |= (1 << (4*i+j));
        }
        auto emit=[](const ChVector3d& v){std::cout<<','<<v.x()<<','<<v.y()<<','<<v.z();};
        std::cout<<kind<<','<<step<<','<<alive<<','<<count;
        for(auto& p:nodes){emit(p->GetPos());emit(p->GetPosDt());}
        std::cout<<','<<record->hits.size();
        for(auto& [key,h]:record->hits){
            std::cout<<','<<h.a<<','<<h.b<<','<<h.gap;
            emit(h.normal);emit(h.impulse);
        }
        std::cout<<'\n';
    }
}
int main(){std::cout<<std::setprecision(17);for(int i=0;i<3;i++)run(i);}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -DCH_API_COMPILE_PERIDYNAMICS \
    -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" \
    "$tmp/reference.cpp" "$root/src/chrono_peridynamics/"{ChNodePeri,ChMatterPeriBB,ChPeridynamics}.cpp \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
OMP_NUM_THREADS=1 "$tmp/reference" > "$out/peri-fragments.csv"
if [[ -n ${3:-} ]]; then
    node "$(dirname "$0")/../../../rust/tests/peri_fragments.mjs" "$3" "$out/peri-fragments.csv"
fi
