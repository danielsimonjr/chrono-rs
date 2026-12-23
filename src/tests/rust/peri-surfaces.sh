#!/usr/bin/env bash
# Usage: bash peri-surfaces.sh BUILD OUT [chrono_rs.wasm]
# One contact surface per matter: ChMatterPeriBB matters, each with its own
# ChContactMaterialNSC (ChMatterPeri::SetContactMaterial), in one
# ChPeridynamics, 50 steps of 1/128 s in a ChSystemNSC with Bullet contact
# and PSOR (100 iterations, tolerance 1e-12), no gravity. Every node is a
# boundary node and no two nodes of one matter start within a horizon, so no
# bond forms and each contact is isolated. Each ChPeridynamics::Fill call
# fills one node, so its collision radius, horizon and Bullet envelope
# max(0, h/2 - r) (ChMatterPeridynamics.h:300-312) follow the factors of
# that call: A (horizon 1.5, collision 0.5, spacing 0.125: envelope
# 0.03125 m), B (0.8 and 0.6: r > h/2, envelope 0) and C (2.0 and 0.3).
# Scene 0: matters A (friction 0.3, restitution 0.6) and B (0.7, 0.45):
# a sliding and a sticking A-B pair; a node filled into B with the factors
# of A and then added to A, which takes the surface of A, the first matter
# of AddMatter (ComputeCollisionStateChanges, guarded by is_colliding),
# against a B node; and a node of no matter, which never collides, crossing
# an A node.
# Scene 1: compliant surfaces A (friction 0.4, restitution 0, compliance
# 2e-5, tangential compliance 1e-5, damping 0.05) and B (0.25, 0.5, 3e-5,
# 4e-5, 0.02): one A-B pair and one A-A pair.
# Scene 2: three matters A, B (as in scene 0) and C (friction 0.5,
# restitution 0.8): one pair each of A-B, A-C and B-C.
# The composite material takes the minimum of friction, restitution and
# damping and the sum of the compliances (ChContactMaterial.h:161-165).
# Rows: scene, step, node count, each xyz and vxyz, loaded contact count,
# then each ordered pair i,j, signed gap, unit normal i to j and impulse on j.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/peri-surfaces.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/solver/ChSolverPSOR.h"
#include "chrono_peridynamics/ChPeridynamics.h"
#include "chrono_peridynamics/ChMatterPeriBB.h"
#include <algorithm>
#include <iomanip>
#include <iostream>
#include <map>
#include <stdexcept>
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

std::shared_ptr<ChContactMaterialNSC> surface(float mu,float e,float c=0,float ct=0,float damping=0) {
    auto s=chrono_types::make_shared<ChContactMaterialNSC>();
    s->SetFriction(mu); s->SetRestitution(e);
    s->SetCompliance(c); s->SetComplianceT(ct); s->SetDampingF(damping);
    return s;
}

// Fill factors of the kinds A, B and C (horizon, collision radius) at spacing 0.125.
const double factors[3][2]={{1.5,.5},{.8,.6},{2.,.3}};

void run(int scene) {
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
    auto cloud=chrono_types::make_shared<ChPeridynamics>();
    sys.Add(cloud);
    std::vector<std::shared_ptr<ChMatterPeriBB>> m;
    std::vector<std::shared_ptr<ChContactMaterialNSC>> surfaces;
    if(scene==1) surfaces={surface(.4f,0,2e-5f,1e-5f,.05f),surface(.25f,.5f,3e-5f,4e-5f,.02f)};
    else surfaces={surface(.3f,.6f),surface(.7f,.45f)};
    if(scene==2) surfaces.push_back(surface(.5f,.8f));
    for(auto& s:surfaces){
        m.push_back(chrono_types::make_shared<ChMatterPeriBB>());
        m.back()->SetContactMaterial(s);
        cloud->AddMatter(m.back());
    }
    struct Seed {int matter,kind; double x,mass; ChVector3d v;};
    // One pair every 2 m along x, 0.24 m apart: farther than every horizon.
    std::vector<Seed> seeds;
    auto pair=[&](int a,int b,double x,ChVector3d va,ChVector3d vb){
        seeds.push_back({a,a,x-.12,1.,va});
        seeds.push_back({b,b,x+.12,2.,vb});
    };
    if(scene==0){
        pair(0,1,0,{.6,.5,0},{-.6,-.2,0});
        pair(0,1,2,{.6,.05,0},{-.6,0,.03});
        pair(1,1,4,{.6,.4,0},{-.6,-.3,0});
        seeds[4].kind=0;  // filled into B with the factors of A, then added to A
        pair(-1,0,6,{.6,0,0},{-.6,0,0});
        seeds[6].kind=0;
    } else if(scene==1){
        pair(0,1,0,{.6,.5,0},{-.6,-.2,0});
        pair(0,0,2,{.6,.3,0},{-.6,0,.1});
    } else {
        pair(0,1,0,{.6,.5,0},{-.6,-.2,0});
        pair(0,2,2,{.6,.4,0},{-.6,-.1,0});
        pair(1,2,4,{.6,.2,0},{-.6,-.3,0});
    }
    auto record=chrono_types::make_shared<Impact>();
    for(auto& s:seeds){
        std::vector<ChVector3d> points{{s.x,0,0}};
        const double h=factors[s.kind][0], r=factors[s.kind][1];
        // A node of no matter: Fill through a matter that the cloud does not hold.
        // ChNodePeri::SetHorizonRadius and SetCollisionRadius cannot be used
        // instead: both dereference the missing collision model (ChNodePeri.cpp:50, 57).
        auto matter=s.matter<0 ? chrono_types::make_shared<ChMatterPeriBB>() : m[s.matter];
        cloud->Fill(matter,points,.125,s.mass,1./512.,h,r,CSYSNORM);
        auto n=cloud->GetNodes().back();
        n->is_boundary=true;
        n->SetPosDt(s.v);
    }
    if(scene==0) m[0]->AddNode(cloud->GetNodes()[4]);
    const auto& nodes=cloud->GetNodes();
    for(size_t i=0;i<nodes.size();i++) record->ids[nodes[i].get()]=i;
    ChPeridynamics::SetupInitialBonds(&sys,cloud);
    for(auto& k:m) if(k->GetNbonds()) throw std::runtime_error("unexpected bond");
    for(int step=0;step<=50;step++) {
        record->hits.clear();
        if(step) {
            sys.DoStepDynamics(dt);
            sys.GetContactContainer()->ReportAllContacts(record);
        }
        auto emit=[](const ChVector3d& v){std::cout<<','<<v.x()<<','<<v.y()<<','<<v.z();};
        std::cout<<scene<<','<<step<<','<<nodes.size();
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
OMP_NUM_THREADS=1 "$tmp/reference" > "$out/peri-surfaces.csv"
if [[ -n ${3:-} ]]; then
    node "$(dirname "$0")/../../../rust/tests/peri_surfaces.mjs" "$3" "$out/peri-surfaces.csv"
fi
