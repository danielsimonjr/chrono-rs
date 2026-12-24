#!/usr/bin/env bash
# Usage: bash fea-bullet-resistance.sh BUILD OUT (shared Chrono_core)
# OUT/cpp.csv columns: case, tip first, count, force on tip, gap, normal
# from floor to tip, floor and tip witnesses. Floor then tip each append
# world force, force moment about updated COM, position, quaternion wxyz,
# velocity and local spin. Last three columns are the direct couple on tip.
# Cases 3 and 4 set only the rolling or only the spinning length.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/resistance.cpp" <<'CPP'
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
    ChVector3d force, couple, normal, low, high;
    double gap;
    bool OnReportContact(const ChVector3d& a, const ChVector3d& b, const ChMatrix33<>& plane,
                         double distance, double, const ChVector3d& reaction, const ChVector3d& torque,
                         ChContactable* first, ChContactable* second, int offset) override {
        if (offset != 0 || !((first == floor && second == tip) || (first == tip && second == floor)))
            throw std::runtime_error("Unexpected rigid pair");
        const double sign = first == floor ? 1. : -1.;
        normal = sign * plane.GetAxisX();
        force = sign * (plane * reaction);
        couple = sign * (plane * torque);
        low = first == floor ? a : b;
        high = first == floor ? b : a;
        gap = distance;
        return true;
    }
};

void run(int scenario, bool reverse) {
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
    material->SetFriction(.5f);
    material->SetRestitution(0.f);
    material->SetRollingFriction(scenario == 4 ? 0.f : 1.f/32);
    material->SetSpinningFriction(scenario == 3 ? 0.f : 1.f/64);
    if (scenario == 1) {
        material->SetCompliance(1.f/32768);
        material->SetComplianceT(1.f/65536);
        material->SetComplianceRolling(1.f/131072);
        material->SetComplianceSpinning(1.f/262144);
        material->SetDampingF(1.f/64);
    }
    auto body = [&](const ChVector3d& a, const ChVector3d& b, const ChVector3d& c) {
        auto mesh = std::make_shared<ChTriangleMeshConnected>();
        mesh->AddTriangle(a, b, c);
        auto rigid = std::make_shared<ChBody>();
        rigid->AddCollisionShape(std::make_shared<ChCollisionShapeTriangleMesh>(material, mesh, false, false, 1./16.));
        rigid->EnableCollision(true);
        return rigid;
    };
    auto floor = body({-1.,-1.,0.}, {2.,-1.,0.}, {-1.,2.,0.});
    floor->SetMass(8.);
    floor->SetInertiaXX({2.,3.,4.});
    floor->SetFixed(true);
    auto tip = body(VNULL, {1.,0.,1.}, {0.,1.,1.});
    tip->SetMass(8.);
    tip->SetInertiaXX({2.,3.,4.});
    constexpr double gap = -1./1024.;
    tip->SetPos({0.,0.,.125 + gap});
    const ChVector3d velocity(.125, 0., -.25);
    const auto omega = ChVector3d(1., -2., 3.) * (scenario == 2 ? .001 : 1.);
    tip->SetPosDt(velocity);
    tip->SetAngVelLocal(omega);
    sys.AddBody(reverse ? tip : floor);
    sys.AddBody(reverse ? floor : tip);
    if (!sys.DoStepDynamics(dt) || sys.GetNumContacts() != 1 || solver->GetIterations() != 4)
        throw std::runtime_error("Unexpected contact count or solver iterations");

    auto hit = std::make_shared<Contact>();
    hit->floor = floor.get();
    hit->tip = tip.get();
    auto contacts = sys.GetContactContainer();
    contacts->ReportAllContacts(hit);
    contacts->ComputeContactForces();

    // The container reports only the moment of the force about the
    // updated center. The contact callback reports the couple separately.
    if (!(hit->gap == gap && hit->normal == ChVector3d(0.,0.,1.) &&
          hit->low == ChVector3d(0.,0.,1./16.) && hit->high == ChVector3d(0.,0.,1./16. + gap) &&
          (floor->GetContactForce() + hit->force).Length() < 1e-12 &&
          (tip->GetContactForce() - hit->force).Length() < 1e-12 &&
          (floor->GetContactTorque() + Vcross(hit->low, hit->force)).Length() < 1e-12 &&
          (tip->GetContactTorque() - Vcross(hit->high - tip->GetPos(), hit->force)).Length() < 1e-12))
        throw std::runtime_error("Unexpected contact geometry or resultant");

    // Apply the couple, incoming witness lever arm and gyroscopic torque.
    auto momentum = [](const ChVector3d& w) { return ChVector3d(2*w.x(), 3*w.y(), 4*w.z()); };
    const auto torque = hit->couple + Vcross(ChVector3d(0.,0.,-1./16.), hit->force)
                        - Vcross(omega, momentum(omega));
    const auto dl = momentum(tip->GetAngVelLocal()) - momentum(omega);
    if (!((dl - dt * torque).Length() < 1e-12 && hit->couple.z() * omega.z() < 0.))
        throw std::runtime_error("Unexpected resistance impulse");

    // With no spin limit Chrono still applies the spin impulse. With
    // no rolling resistance it explicitly zeros both tangent torques.
    if ((scenario == 3 && std::abs(hit->couple.z()) <= hit->force.z()/64.) ||
        (scenario == 4 && (hit->couple.x() != 0. || hit->couple.y() != 0.)))
        throw std::runtime_error("Unexpected single-axis resistance");

    // In the high-spin cases the final angular projection increases the
    // reported normal multiplier after the last linear velocity update.
    const auto difference = dt * hit->force - tip->GetMass() * (tip->GetPosDt() - velocity);
    if (!(std::hypot(difference.x(), difference.y()) < 1e-12 &&
          (scenario == 2 ? std::abs(difference.z()) < 1e-12 : difference.z() > 0.)))
        throw std::runtime_error("Unexpected projection residual");

    std::cout << scenario << ',' << reverse << ",1";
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
    emit(hit->couple);
    std::cout << '\n';
}

int main() {
    std::cout << std::setprecision(17);
    for (int scenario : {0, 1, 2, 3, 4})
        for (bool reverse : {false, true})
            run(scenario, reverse);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/resistance.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/resistance"
"$out/resistance" > "$out/cpp.csv"
