#!/usr/bin/env bash
# bash mesh-torque.sh BUILD OUT (shared Chrono_core, default float Bullet)
# Both meshes move and rotate. Off-diagonal terms are signed matrix entries.
# World loads are held for four substeps. Rows: reverse, step, time, hits,
# push, tip and plate torques, then for each body (tip first) position,
# quaternion wxyz, velocity, world spin, force and contact torque at updated COM.
# Last fields: gap, plate-to-tip normal, two witnesses, force on tip.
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
tmp=$(mktemp -d "${TMPDIR:-/tmp}/mesh-torque.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/collision/ChCollisionShapeTriangleMesh.h"
#include "chrono/geometry/ChTriangleMeshConnected.h"
#include "chrono/physics/ChBody.h"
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

struct Report : ChContactContainer::ReportContactCallback {
    ChBody* plate;
    bool OnReportContact(const ChVector3d& a, const ChVector3d& b, const ChMatrix33<>& plane,
                         double gap, double radius, const ChVector3d& force, const ChVector3d&,
                         ChContactable* first, ChContactable*, int) override {
        const bool forward = first == plate;
        std::cout << ',' << gap;
        xyz(forward ? plane.GetAxisX() : -plane.GetAxisX());
        xyz(forward ? a : b);
        xyz(forward ? b : a);
        xyz((plane*force)*(forward ? 1. : -1.));
        return true;
    }
};

void run(bool reverse) {
    const double dt = 1./1024;
    ChSystemNSC sys;
    sys.SetMaxPenetrationRecoverySpeed(.002);
    sys.SetSolverType(ChSolver::Type::BARZILAIBORWEIN);
    auto solver = sys.GetSolver()->AsIterative();
    solver->EnableDiagonalPreconditioner(false);
    solver->SetMaxIterations(300);
    solver->SetTolerance(1e-11);
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    sys.SetGravitationalAcceleration(VNULL);
    auto material = std::make_shared<ChContactMaterialNSC>();
    material->SetFriction(.0625f);
    material->SetRestitution(0);
    auto make_body = [&](bool lower) {
        auto body = std::make_shared<ChBody>();
        auto mesh = std::make_shared<ChTriangleMeshConnected>();
        if (lower) {
            body->SetMass(5);
            body->SetInertiaXX({1.5,2,2.25});
            body->SetInertiaXY({-.125,.25,.0625});
            mesh->GetCoordsVertices() = {{-2,-2,0},{2,-2,0},{0,2,0}};
            body->SetAngVelParent({-.125,.25,-.5});
            body->SetPosDt({-.05,.1,0});
        } else {
            body->SetMass(3);
            body->SetInertiaXX({1.25,1.5,2});
            body->SetInertiaXY({.125,.0625,-.125});
            mesh->GetCoordsVertices() = {{.0625,0,0},{-.2,.2,.25},{.2,.2,.25}};
            body->SetAngVelParent({.5,1,2});
            body->SetPos({-.0625,0,.0625-dt});
            body->SetPosDt({.1,.02,-.125});
        }
        mesh->GetIndicesVertices()={{0,1,2}};
        body->AddCollisionShape(std::make_shared<ChCollisionShapeTriangleMesh>(material,mesh,false,false,1./32));
        body->GetCollisionModel()->SetEnvelope(0);
        body->EnableCollision(true);
        return body;
    };
    auto plate = make_body(true);
    auto tip = make_body(false);
    sys.AddBody(reverse ? tip : plate);
    sys.AddBody(reverse ? plate : tip);
    auto report = std::make_shared<Report>();
    report->plate = plate.get();
    auto lower = plate->AddAccumulator();
    auto upper = tip->AddAccumulator();
    for (int step=1; step<=96; ++step) {
        double phase = ((step-1)/4) * CH_2PI / 24;
        double c = std::cos(phase), s = std::sin(phase);
        double push = 64 + 16*c;
        ChVector3d tip_torque(12*s, -8*c, 3*s+9*c);
        ChVector3d plate_torque(4*c, 16*s, 5*c-8*s);
        plate->EmptyAccumulator(lower);
        tip->EmptyAccumulator(upper);
        plate->AccumulateForce(lower,{0,0,push},plate->GetPos(),false);
        tip->AccumulateForce(upper,{0,0,-push},tip->GetPos(),false);
        plate->AccumulateTorque(lower,plate_torque,false);
        tip->AccumulateTorque(upper,tip_torque,false);
        if (!sys.DoStepDynamics(dt)) throw std::runtime_error("dynamics step failed");
        std::cout << reverse << ',' << step << ',' << sys.GetChTime()
                  << ',' << sys.GetNumContacts() << ',' << push;
        xyz(tip_torque);
        xyz(plate_torque);
        for (const auto& body : {tip,plate}) {
            xyz(body->GetPos());
            auto q=body->GetRot();
            std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
            xyz(body->GetPosDt());
            xyz(body->GetAngVelParent());
            xyz(body->GetContactForce());
            xyz(body->GetContactTorque());
        }
        sys.GetContactContainer()->ReportAllContacts(report);
        std::cout << '\n';
    }
}
int main() {
    std::cout << std::setprecision(17);
    run(false);
    run(true);
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$build" -isystem "$eigen" \
    "$tmp/reference.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/cpp.csv"
