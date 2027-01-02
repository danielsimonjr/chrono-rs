#!/usr/bin/env bash
# Usage: bash peri-composite.sh BUILD OUT [chrono_rs.wasm]
# Two ChMatterPeriBB matters in one ChPeridynamics, 50 steps of 1/128 s in a
# ChSystemNSC with Bullet contact and PSOR.
# Scene 0: two exposed two-node fragments, one per matter (Young's modulus
# 128 and 512 Pa, stretch limits 0.02 and 0.5, damping 0 and 0.01 s, node
# masses 1 and 2 kg), side by side inside one horizon and approaching each
# other: the first breaks, the second stays intact without its nodes coming
# into contact, and they collide across the matters, which never bond.
# Scene 1: the layered ChPeridynamics::FillBox of a 3 x 1 x 1 m box (spacing
# 0.5, density 800, horizon factor 2.1, layers 1.25 and 2.0 m thick) whose
# middle cells are shared by both matters (Young's modulus 2e4 and 5e4 Pa,
# stretch limits 0.01 and 0.05, damping 0 and 0.002 s), with gravity
# (0, -9.81, 0), boundary flags cleared and an initial stretching velocity
# 0.4 x along x.
# Scene 2: scene 0 with the second fragment at -2 and -1 m/s like the first:
# its nodes, joined by an intact bond, came into contact before
# ChMatterPeriBase::HasIntactBond excluded such contacts. The committed rows
# of this scene are historical: they check System::set_contact_quirks. This
# script now writes rows without that contact, which differ from step 32 on.
# Keep the committed rows of scene 2 when you regenerate the file.
# Scene 3: two rows of four interior nodes at spacing 0.25 m filled with
# horizon factors 1.5 and 3.1 (horizons 0.375 and 0.775 m, collision factor
# 0.25, masses 1 and 2 kg, volume 1/64 m3 each, Young's modulus 128 and
# 512 Pa, stretch limit 0.5, damping 0 and 0.01 s), 1 m apart, stretched
# at 0.4 x along x without gravity: each matter bonds within the horizon of
# its own nodes (3 and 6 bonds) and no node is exposed.
# Rows: scene, step, intact bonds of matter 0 and 1, node count, each xyz and
# vxyz, loaded contact count, then each ordered pair i,j, signed gap, unit
# normal i to j and impulse on j.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/peri-composite.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/physics/ChSystemNSC.h"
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

void run(int scene) {
    ChSystemNSC sys;
    sys.SetNumThreads(1);
    sys.SetGravitationalAcceleration(scene==1 ? ChVector3d(0,-9.81,0) : VNULL);
    const bool fragments=scene==0 || scene==2;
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
    auto cloud=chrono_types::make_shared<ChPeridynamics>();
    sys.Add(cloud);
    std::shared_ptr<ChMatterPeriBB> m[2];
    for(int k=0;k<2;k++){
        m[k]=chrono_types::make_shared<ChMatterPeriBB>();
        m[k]->SetContactMaterial(surface);
        cloud->AddMatter(m[k]);
    }
    if(fragments) {
        m[0]->SetYoungModulus(128.); m[0]->damping=0;   m[0]->max_stretch=.02;
        m[1]->SetYoungModulus(512.); m[1]->damping=.01; m[1]->max_stretch=.5;
        for(int k=0;k<2;k++){
            const double x=(2*k-1)*5./64;
            std::vector<ChVector3d> points{{x,.25,0.},{x,.25+5./32,0.}};
            cloud->Fill(m[k],points,.125,2.*(k+1),2./512.,1.5,.5,CSYSNORM);
        }
    } else if(scene==3) {
        m[0]->SetYoungModulus(128.); m[0]->damping=0;   m[0]->max_stretch=.5;
        m[1]->SetYoungModulus(512.); m[1]->damping=.01; m[1]->max_stretch=.5;
        for(int k=0;k<2;k++){
            std::vector<ChVector3d> points;
            for(int j=0;j<4;j++) points.push_back({.25*j,1.*k,0.});
            cloud->Fill(m[k],points,.25,1.+k,1./64.,k ? 3.1:1.5,.25,CSYSNORM);
        }
    } else {
        m[0]->SetYoungModulus(2e4); m[0]->damping=0;    m[0]->max_stretch=.01;
        m[1]->SetYoungModulus(5e4); m[1]->damping=.002; m[1]->max_stretch=.05;
        cloud->FillBox({{m[0],1.25},{m[1],2.0}},ChVector3d(3,1,1),.5,800.,CSYSNORM,2.1,.375,0.);
    }
    auto record=chrono_types::make_shared<Impact>();
    const auto& nodes=cloud->GetNodes();
    const auto count=nodes.size();
    for(size_t i=0;i<count;i++){
        auto p=nodes[i];
        if(fragments){
            p->is_boundary=true;
            p->SetPosDt({i<2 ? .5:-.5,i<2 || scene==2 ? (i%2 ? -1.:-2.) : (i%2 ? -1.4:-1.6),0});
        } else {
            p->is_boundary=false;
            p->SetPosDt({.4*p->GetPos().x(),0,0});
        }
        record->ids[p.get()]=i;
    }
    ChPeridynamics::SetupInitialBonds(&sys,cloud);
    for(int step=0;step<=50;step++) {
        record->hits.clear();
        if(step) {
            sys.DoStepDynamics(dt);
            sys.GetContactContainer()->ReportAllContacts(record);
        }
        auto emit=[](const ChVector3d& v){std::cout<<','<<v.x()<<','<<v.y()<<','<<v.z();};
        std::cout<<scene<<','<<step;
        for(int k=0;k<2;k++){
            int alive=0;
            for(auto& [key,bond]:m[k]->GetMapOfBonds()) alive+=!bond.broken;
            std::cout<<','<<alive;
        }
        std::cout<<','<<count;
        for(auto& p:nodes){emit(p->GetPos());emit(p->GetPosDt());}
        std::cout<<','<<record->hits.size();
        for(auto& [key,h]:record->hits){
            std::cout<<','<<h.a<<','<<h.b<<','<<h.gap;
            emit(h.normal);emit(h.impulse);
        }
        std::cout<<'\n';
    }
}
int main(){std::cout<<std::setprecision(17);for(int i=0;i<4;i++)run(i);}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -DCH_API_COMPILE_PERIDYNAMICS \
    -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" \
    "$tmp/reference.cpp" "$root/src/chrono_peridynamics/"{ChNodePeri,ChMatterPeriBB,ChPeridynamics}.cpp \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
OMP_NUM_THREADS=1 "$tmp/reference" > "$out/peri-composite.csv"
if [[ -n ${3:-} ]]; then
    node "$(dirname "$0")/../../../rust/tests/peri_composite.mjs" "$3" "$out/peri-composite.csv"
fi
