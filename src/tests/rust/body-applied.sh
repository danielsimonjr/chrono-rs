#!/usr/bin/env bash
# bash body-applied.sh BUILD OUT
# Compare ChBody::GetAppliedForce/Torque and GetContactForce/Torque after
# scatter and lazy accumulator changes, with and without gyroscopic torque.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
if [[ $(setting CH_USE_BULLET_DOUBLE) != OFF ]]; then
    echo 'Use a build with CH_USE_BULLET_DOUBLE=OFF' >&2
    exit 1
fi
tmp=$(mktemp -d "${TMPDIR:-/tmp}/body-applied.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/collision/ChCollisionShapeTriangleMesh.h"
#include "chrono/geometry/ChTriangleMeshConnected.h"
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChLinkTSDA.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/physics/ChSystemNSC.h"
#include <cmath>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
using namespace chrono;
void xyz(ChVector3d v) {
    std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
}


void run(bool smc, bool gyro) {
    const double dt = 1./1024;
    std::shared_ptr<ChSystem> system;
    std::shared_ptr<ChContactMaterial> material;
    if (smc) {
        auto smooth = std::make_shared<ChSystemSMC>();
        smooth->UseMaterialProperties(false);
        smooth->SetContactForceModel(ChSystemSMC::Hooke);
        system = smooth;
        auto coefficients = std::make_shared<ChContactMaterialSMC>();
        coefficients->SetKn(8192);
        coefficients->SetKt(512);
        coefficients->SetGn(0);
        coefficients->SetGt(0);
        material = coefficients;
    } else {
        system = std::make_shared<ChSystemNSC>();
        material = std::make_shared<ChContactMaterialNSC>();
    }
    auto& sys = *system;
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    sys.SetMaxPenetrationRecoverySpeed(.01);
    sys.SetSolverType(ChSolver::Type::PSOR);
    auto solver = sys.GetSolver()->AsIterative();
    solver->SetMaxIterations(50);
    solver->SetTolerance(0);
    sys.SetGravitationalAcceleration({0,0,-2});
    material->SetFriction(.125f);
    material->SetRestitution(0);
    auto make_body = [&](bool lower) {
        auto body = std::make_shared<ChBody>();
        body->SetMass(lower ? 5 : 3);
        body->SetInertiaXX({1,1.25,1.5});
        body->SetUseGyroTorque(gyro);
        auto mesh = std::make_shared<ChTriangleMeshConnected>();
        if (lower) {
            mesh->GetCoordsVertices() = {{-2,-2,0},{2,-2,0},{0,2,0}};
        } else {
            mesh->GetCoordsVertices() = {{.0625,0,0},{-.2,.2,.25},{.2,.2,.25}};
            body->SetAngVelParent({.5,1,2});
            body->SetPos({-.0625,0,.0625-dt});
            body->SetPosDt({.125,.125,-.125});
        }
        mesh->GetIndicesVertices()={{0,1,2}};
        body->AddCollisionShape(std::make_shared<ChCollisionShapeTriangleMesh>(material, mesh, false, false, 1./32));
        body->GetCollisionModel()->SetEnvelope(0);
        body->EnableCollision(true);
        sys.AddBody(body);
        return body;
    };
    auto plate = make_body(true);
    auto tip = make_body(false);
    auto spring = std::make_shared<ChLinkTSDA>();
    spring->Initialize(plate, tip, true, {.25,.125,0}, {0,-.125,.25});
    spring->SetRestLength(.375);
    spring->SetSpringCoefficient(64);
    spring->SetDampingCoefficient(2);
    sys.AddLink(spring);
    auto slot = tip->AddAccumulator();
    if (tip->GetAppliedForce().Length() || tip->GetAppliedTorque().Length())
        throw std::runtime_error("premature load");
    for (int step = 1; step <= 16; ++step) {
        tip->EmptyAccumulator(slot);
        tip->AccumulateForce(slot, {1,-.25,step <= 8 ? -8. : 256.}, {.125,0,-.25}, true);
        tip->AccumulateTorque(slot, {.5,.25,-.125}, false);
        sys.DoStepDynamics(dt);
        // Just the first query samples the (whole-system) residual.
        tip->AccumulateTorque(slot, {.25,0,0}, true);
        auto force = plate->GetAppliedForce();
        auto torque = tip->GetAppliedTorque();
        tip->AccumulateTorque(slot, {16,0,0}, true);
        if ((tip->GetAppliedTorque()-torque).Length() != 0)
            throw std::runtime_error("missing cache");
        std::cout << smc << ',' << gyro << ',' << step << ',' << sys.GetNumContacts();
        for (auto body : {plate,tip}) {
            xyz(body->GetPos());
            xyz(body->GetPosDt());
            xyz(body->GetAngVelParent());
            xyz(body->GetAppliedForce());
            xyz(body->GetAppliedTorque());
            xyz(body->GetContactForce());
            xyz(body->GetContactTorque());
        }
        std::cout << '\n';
    }
}

int main() {
    std::cout << std::setprecision(17);
    for (bool smc : {false,true})
        for (bool gyro : {false,true})
            run(smc,gyro);
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$build" -isystem "$eigen" \
    "$tmp/reference.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/cpp.csv"
