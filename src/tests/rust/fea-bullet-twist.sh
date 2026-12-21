#!/usr/bin/env bash
# Usage: bash fea-bullet-twist.sh BUILD OUT (shared Chrono_core)
# OUT/cpp.csv has one step for each spin and insertion order. Columns:
# spin Y, tip first, count, force on tip, gap, floor-to-tip normal, floor
# and tip witnesses. Floor then tip each append world force, world torque
# about updated COM, position, quaternion wxyz, velocity and local spin.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/twist.cpp" <<'CPP'
#include <cmath>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>

#include "chrono/collision/ChCollisionShapeTriangleMesh.h"
#include "chrono/geometry/ChTriangleMeshConnected.h"
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChContactContainer.h"
#include "chrono/physics/ChContactMaterialNSC.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/solver/ChSolverLumpedPSOR.h"
#include "chrono/timestepper/ChTimestepperExplicit.h"

using namespace chrono;

constexpr double dt = 1./128.;

void emit(const ChVector3d& v) {
    std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
}

struct Contact : ChContactContainer::ReportContactCallback {
    ChBody* floor;
    ChBody* tip;
    ChVector3d force, normal, low, high;
    double gap;
    bool OnReportContact(const ChVector3d& a, const ChVector3d& b, const ChMatrix33<>& plane,
                         double distance, double, const ChVector3d& reaction, const ChVector3d&,
                         ChContactable* first, ChContactable* second, int offset) override {
        if (offset != 0 || !((first == floor && second == tip) || (first == tip && second == floor)))
            throw std::runtime_error("Unexpected rigid pair");
        const double sign = first == floor ? 1. : -1.;
        normal = sign * plane.GetAxisX();
        force = sign * (plane * reaction);
        low = first == floor ? a : b;
        high = first == floor ? b : a;
        gap = distance;
        return true;
    }
};

void run(double spin, bool reverse) {
    ChSystemNSC sys;
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    sys.SetNumThreads(1, 1, 1);
    sys.SetGravitationalAcceleration(VNULL);
    auto integrator = std::make_shared<ChTimestepperEulerSemiImplicit>(&sys);
    auto projected = std::make_shared<ChTimestepperExplicitProjected>(&sys, integrator);
    projected->SetStabilizationFactor(.75);
    projected->SetMaxPenetrationRecoverySpeed(1./256.);
    sys.SetTimestepper(projected);
    auto solver = std::make_shared<ChSolverLumpedPSOR>();
    solver->SetMaxIterations(4);
    solver->SetTolerance(0.);
    solver->EnableWarmStart(false);
    sys.SetSolver(solver);

    sys.SetMinBounceSpeed(0.);
    ChCollisionModel::SetDefaultSuggestedEnvelope(1./128.);
    auto material = std::make_shared<ChContactMaterialNSC>();
    material->SetFriction(0.f);
    material->SetRestitution(.5f);
    auto body = [&](const ChVector3d& a, const ChVector3d& b, const ChVector3d& c) {
        auto mesh = std::make_shared<ChTriangleMeshConnected>();
        mesh->AddTriangle(a, b, c);
        auto rigid = std::make_shared<ChBody>();
        rigid->AddCollisionShape(std::make_shared<ChCollisionShapeTriangleMesh>(material, mesh, false, false, 1./16.));
        rigid->EnableCollision(true);
        return rigid;
    };
    // Suppress recoil to approximate prescribed translation plus rotation.
    auto floor = body({-1.,-1.,0.}, {2.,-1.,0.}, {-1.,2.,0.});
    floor->SetMass(1e24);
    floor->SetInertiaXX({1e24,1e24,1e24});
    floor->SetPosDt({1.,0.,.25});
    floor->SetAngVelLocal({0.,spin,0.});
    auto tip = body(VNULL, {1.,0.,1.}, {0.,1.,1.});
    tip->SetMass(8.);
    tip->SetInertiaXX({2.,3.,4.});
    tip->SetPos({0.,0.,.125});
    sys.AddBody(reverse ? tip : floor);
    sys.AddBody(reverse ? floor : tip);
    if (!sys.DoStepDynamics(dt) || sys.GetNumContacts() != 1 || solver->GetIterations() != 4)
        throw std::runtime_error("Expected one impact and four sweeps");

    auto hit = std::make_shared<Contact>();
    hit->floor = floor.get();
    hit->tip = tip.get();
    auto contacts = sys.GetContactContainer();
    contacts->ReportAllContacts(hit);
    contacts->ComputeContactForces();

    // The predicted floor center moves by dt along X. Its Y spin adds
    // spin*dt to the speed at the witness for the restitution term only.
    // Allow the small residual from the four projected sweeps.
    const double outgoing = .25 + .5 * (.25 + spin * dt);
    const ChVector3d point(0., 0., 1./16.);
    if (!(hit->gap == 0. && hit->low == point && hit->high == point &&
          hit->normal == ChVector3d(0.,0.,1.) &&
          (tip->GetPosDt() - ChVector3d(0.,0.,outgoing)).Length() < 3e-9 &&
          (tip->GetPosDt() * 8. - dt * hit->force).Length() < 1e-12))
        throw std::runtime_error("Unexpected impact geometry or rebound impulse");
    if (!((floor->GetContactForce() + hit->force).Length() < 1e-12 &&
          (tip->GetContactForce() - hit->force).Length() < 1e-12 &&
          (floor->GetContactTorque() + Vcross(point - floor->GetPos(), hit->force)).Length() < 1e-12 &&
          tip->GetContactTorque().Length() < 1e-12))
        throw std::runtime_error("Unexpected contact resultants");

    std::cout << spin << ',' << reverse << ",1";
    emit(hit->force);
    std::cout << ',' << hit->gap;
    for (const auto& point : {hit->normal, hit->low, hit->high})
        emit(point);
    for (const auto& rigid : {floor, tip}) {
        emit(rigid->GetContactForce());
        emit(rigid->GetContactTorque());
        emit(rigid->GetPos());
        const auto q = rigid->GetRot();
        std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
        emit(rigid->GetPosDt());
        emit(rigid->GetAngVelLocal());
    }
    std::cout << '\n';
}

int main() {
    std::cout << std::setprecision(17);
    for (double spin : {-1., 1.})
        for (bool reverse : {false, true})
            run(spin, reverse);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/twist.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/twist"
"$out/twist" > "$out/cpp.csv"
