#!/usr/bin/env bash
# Usage: bash fea-bullet-reuse.sh BUILD OUT (shared Chrono_core)
# OUT/cpp.csv contains two steps per row, starting as in fea-bullet-compliant.sh.
# Columns: floor spin Y, tip first, clear contact slots, bounce, CFM N/U/V
# for each step, second gap, force on tip xyz for each step.
# A cleared slot starts fresh. Otherwise the first step's compliance terms
# persist through either a material switch to zero or a bounce.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/reuse.cpp" <<'CPP'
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
#include "chrono/solver/ChSystemDescriptor.h"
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

void run(double spin, bool reverse, bool clear, bool bounce) {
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
    material->SetCompliance(1.f/32768);
    material->SetComplianceT(1.f/65536);
    material->SetDampingF(1.f/64);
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
    constexpr double penetration = 1./1024.;
    tip->SetPos({0.,0.,.125 - penetration});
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

    const ChVector3d low(0., 0., 1./16.);
    const ChVector3d high(0., 0., 1./16. - penetration);
    if (!(hit->gap == -penetration && hit->low == low && hit->high == high &&
          hit->normal == ChVector3d(0.,0.,1.) && hit->force.x() > 0. &&
          std::hypot(hit->force.x(), hit->force.y()) <= .5 * hit->force.z() + 1e-12 &&
          (tip->GetPosDt() * 8. - dt * hit->force).Length() < 1e-12))
        throw std::runtime_error("Unexpected compliant impact geometry or impulse");
    // Resultants use updated centers. The solver applies the tangential
    // impulse at the incoming tip witness, one sweep radius below its center.
    if (!((floor->GetContactForce() + hit->force).Length() < 1e-12 &&
          (tip->GetContactForce() - hit->force).Length() < 1e-12 &&
          (floor->GetContactTorque() + Vcross(low - floor->GetPos(), hit->force)).Length() < 1e-12 &&
          (tip->GetContactTorque() - Vcross(high - tip->GetPos(), hit->force)).Length() < 1e-12 &&
          std::abs(3. * tip->GetAngVelLocal().y() + dt * hit->force.x() / 16.) < 1e-12))
        throw std::runtime_error("Unexpected contact resultants");

    auto emit_cfm = [&](bool compliant) {
        const auto& rows = sys.GetSystemDescriptor()->GetConstraints();
        if (rows.size() != 3)
            throw std::runtime_error("Expected normal and two tangential constraints");
        for (int i = 0; i < 3; ++i) {
            double cfm = rows[i]->GetComplianceTerm();
            double expected = compliant ? (i == 0 ? .225 : .1125) : 0.;
            if (!(std::abs(cfm - expected) < 1e-14))
                throw std::runtime_error("Unexpected contact compliance term");
            std::cout << ',' << cfm;
        }
    };
    std::cout << spin << ',' << reverse << ',' << clear << ',' << bounce;
    emit_cfm(true);
    const auto first_force = hit->force;
    if (clear)
        contacts->RemoveAllContacts();

    // Keep the evolved poses and spins. A bounce skips the compliance
    // update just as a zero normal compliance does on an ordinary step.
    if (bounce) {
        material->SetRestitution(.5f);
        tip->SetPosDt({0., 0., -1.});
    } else {
        material->SetCompliance(0.f);
        material->SetComplianceT(0.f);
    }
    const auto initial_velocity = tip->GetPosDt();
    if (!sys.DoStepDynamics(dt) || sys.GetNumContacts() != 1 || solver->GetIterations() != 4)
        throw std::runtime_error("Expected a second impact and four sweeps");
    contacts->ReportAllContacts(hit);
    if (!(hit->force.z() > 0. && ((tip->GetPosDt() - initial_velocity) * 8. - dt * hit->force).Length() < 1e-12))
        throw std::runtime_error("Unexpected second impact impulse");
    emit_cfm(!clear);
    std::cout << ',' << hit->gap;
    emit(first_force);
    emit(hit->force);
    std::cout << '\n';
}

int main() {
    std::cout << std::setprecision(17);
    for (double spin : {-1., 1.})
        for (bool reverse : {false, true})
            for (bool bounce : {false, true})
                for (bool clear : {false, true})
                    run(spin, reverse, clear, bounce);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/reuse.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/reuse"
"$out/reuse" > "$out/cpp.csv"
