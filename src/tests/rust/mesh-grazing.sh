#!/usr/bin/env bash
# bash mesh-grazing.sh BUILD OUT (shared Chrono_core, default float Bullet)
# One spinning swept tip just grazes a swept plate midway through the
# interval. Compare original coarse steps with the dyadic refinement.
# Columns: reverse, spin sign, case, coarse, step, dt, time, count,
# tip position, quaternion wxyz, velocity, world angular velocity,
# force and torque on tip about pre-step COM, gap, normal, plate and
# tip witnesses. Geometric fields are zero in the absence of contact.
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
tmp=$(mktemp -d "${TMPDIR:-/tmp}/mesh-grazing.XXXXXXXX")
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
    ChVector3d center;
    bool OnReportContact(const ChVector3d& a, const ChVector3d& b, const ChMatrix33<>& plane,
                         double gap, double radius, const ChVector3d& force, const ChVector3d&,
                         ChContactable* first, ChContactable*, int) override {
        const bool forward = first == plate;
        auto f = (plane*force)*(forward ? 1. : -1.);
        xyz(f);
        xyz(Vcross((forward ? b : a) - center, f));
        std::cout << ',' << gap;
        xyz(forward ? plane.GetAxisX() : -plane.GetAxisX());
        xyz(forward ? a : b);
        xyz(forward ? b : a);
        return true;
    }
};

void run(bool reverse, int sign, int scenario, bool coarse) {
    const double dt = 1./1024;
    const double phase = scenario == 2 ? .8 : .625;
    const double drop = scenario == 0 ? 4e-6 : scenario == 1 ? -4e-6 : 1.25e-6;
    ChSystemNSC sys;
    sys.SetMaxPenetrationRecoverySpeed(.02);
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
            body->SetFixed(true);
        } else {
            body->SetMass(3);
            body->SetInertiaXX({1.25,1.5,2});
            body->SetInertiaXY({.125,.0625,-.125});
            mesh->GetCoordsVertices() = {{0,0,-.125},{-.09,.1,.075},{.09,.1,.075}};
            body->SetPos({0,0,.1875-drop});
            body->SetRot(QuatFromAngleY(-sign*phase*32*dt));
            body->SetAngVelParent({0.,sign*32.,0.});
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
    auto slot = tip->AddAccumulator();
    const ChVector3d load(.5,.25,-1.5), arm(.25,-.125,.125);
    const int count = coarse || scenario == 1 ? 1 : scenario == 0 ? 2 : 3;
    int hits = 0;
    for (int step=1; step<=count; ++step) {
        const double h = count==1 ? dt : (count==2 || step==1 ? dt/2 : dt/4);
        report->center = tip->GetPos();
        tip->EmptyAccumulator(slot);
        tip->AccumulateForce(slot,load,report->center+arm,false);
        if (!sys.DoStepDynamics(h)) throw std::runtime_error("dynamics step failed");
        hits += sys.GetNumContacts();
        std::cout << reverse << ',' << sign << ',' << scenario << ',' << coarse << ','
                  << step << ',' << h << ',' << sys.GetChTime() << ',' << sys.GetNumContacts();
        xyz(tip->GetPos());
        auto q=tip->GetRot();
        std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
        xyz(tip->GetPosDt());
        xyz(tip->GetAngVelParent());
        if (sys.GetNumContacts()) sys.GetContactContainer()->ReportAllContacts(report);
        else for (int i=0; i<16; ++i) std::cout << ",0";
        std::cout << '\n';
    }
    if (hits != (count > 1 ? 1 : 0)) throw std::runtime_error("unexpected grazing contact count");
}
int main() {
    std::cout << std::setprecision(17);
    for (bool reverse : {false,true})
        for (int sign : {1,-1})
            for (int scenario : {0,1,2})
                for (bool coarse : {true,false}) run(reverse,sign,scenario,coarse);
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$build" -isystem "$eigen" \
    "$tmp/reference.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/cpp.csv"
