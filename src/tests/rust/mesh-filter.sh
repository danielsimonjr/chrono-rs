#!/usr/bin/env bash
# bash mesh-filter.sh BUILD OUT [--edit]
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/mesh-filter.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
# Two penetrating mesh probes. Veto one body pair, one end of
# each edge, or both. Switch the decision while contacts persist.
cat >"$tmp/reference.cpp" <<'CPP'
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/collision/ChCollisionShapeTriangleMesh.h"
#include "chrono/geometry/ChTriangleMeshConnected.h"
#include <iomanip>
#include <iostream>
#include <map>
using namespace chrono;
using V = ChVector3d;

struct Filter : ChCollisionSystem::BroadphaseCallback, ChCollisionSystem::NarrowphaseCallback {
    std::map<ChCollisionModel*, int> ids;
    int mode = 0, broad = 0, narrow = 0;
    bool edit = false;
    bool OnBroadphase(ChCollisionModel* a, ChCollisionModel* b) override {
        ++broad;
        return !(mode & 1) || std::max(ids.at(a),ids.at(b)) != 2;
    }
    bool OnNarrowphase(ChCollisionInfo& c) override {
        ++narrow;
        if (edit) {
            const double shift = c.vpA.y()+c.vpB.y() > 0 ? .03125 : -.0625;
            c.vpA.x() += shift;
            c.vpB.x() += shift;
            c.distance = -1./1048576.;
        }
        return !(mode & 2) || c.vpA.y()+c.vpB.y() > 0;
    }
};

void vector_out(V v) { std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z(); }

void run(int phase, bool reverse, bool edit) {
    ChSystemNSC sys;
    sys.SetMaxPenetrationRecoverySpeed(.01);
    sys.SetSolverType(ChSolver::Type::PSOR);
    sys.GetSolver()->AsIterative()->SetMaxIterations(50);
    sys.GetSolver()->AsIterative()->SetTolerance(0);
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    sys.SetGravitationalAcceleration({0,0,-4});
    auto filter=std::make_shared<Filter>();
    filter->edit=edit;
    sys.GetCollisionSystem()->RegisterBroadphaseCallback(filter);
    sys.GetCollisionSystem()->RegisterNarrowphaseCallback(filter);
    auto mat=std::make_shared<ChContactMaterialNSC>();
    mat->SetFriction(.125f);
    mat->SetRestitution(0);
    std::shared_ptr<ChBody> bodies[3];
    for(int i=0;i<3;++i){
        int role=reverse?2-i:i;
        auto body=bodies[role]=std::make_shared<ChBody>();
        body->SetMass(2);
        body->SetInertiaXX({1,1,1});
        body->SetFixed(!role);
        auto surface=std::make_shared<ChTriangleMeshConnected>();
        if(role){
            body->SetPos({role==1?-.75:.75,0,.1171875});
            body->SetPosDt({0,0,role==1?-.5:-.75});
            surface->GetCoordsVertices()={{0,-.125,0},{0,.125,0},{.25,0,.25}};
        } else {
            surface->GetCoordsVertices()={{-4,-3,0},{4,-3,0},{0,4,0}};
        }
        surface->GetIndicesVertices()={{0,1,2}};
        body->AddCollisionShape(std::make_shared<ChCollisionShapeTriangleMesh>(mat,surface,false,false,.0625));
        body->GetCollisionModel()->SetEnvelope(0);
        body->EnableCollision(true);
        filter->ids[body->GetCollisionModel().get()]=role;
        sys.AddBody(body);
    }
    for(int k=0;k<12;++k) {
        filter->mode=(phase+k/3)%4;
        filter->broad=filter->narrow=0;
        if(!sys.DoStepDynamics(1./2048.)) throw std::runtime_error("step failed");
        std::cout<<phase<<','<<reverse<<','<<k<<','<<filter->mode<<','<<filter->broad<<','<<filter->narrow
                 <<','<<sys.GetContactContainer()->GetNumContacts();
        for(int role:{1,2}){
            auto& b=bodies[role];
            vector_out(b->GetPos());vector_out(b->GetPosDt());vector_out(b->GetAngVelParent());
            vector_out(b->GetContactForce());vector_out(b->GetContactTorque());
        }
        std::cout<<'\n';
    }
}
int main(int argc, char** argv){
    std::cout << std::setprecision(17);
    for(int i=0;i<4;++i) for(bool reverse:{false,true}) run(i,reverse,argc==2);
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" \
    "$tmp/reference.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
case ${3:-} in
    '') "$tmp/reference" >"$out/mesh-filter.csv" ;;
    --edit) "$tmp/reference" --edit >"$out/mesh-callback.csv" ;;
    *) exit 2 ;;
esac
