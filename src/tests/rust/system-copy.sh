#!/usr/bin/env bash
# Usage: bash system-copy.sh BUILD OUT (shared Chrono_core)
# ChSystem::Create and ChSystem::Clone. OUT/system-copy.csv, headerless, 17 significant digits:
#   1, method (0 NSC, 1 SMC), stage, then the settings of a system: the lengths of the name and of its "_copy" suffix (5 if the
#      name ends so, else 0), time, gravity (3), the numbers of bodies and links, solver type, iteration limit, timestepper type,
#      max_penetration_recovery_speed, IsSleepingAllowed, the threads (Chrono, collision, Eigen), GetMinBounceSpeed of the
#      contact container (stage 1 of NSC, else 0, as a new container leaves it without a value), then for SMC (else zeros) UsingMaterialProperties, contact force model, adhesion model,
#      tangential displacement model, slip velocity threshold and characteristic impact velocity, and last alpha of the HHT
#      timestepper (0 for another type). Stage 0 is Create, 1 the system with its settings and items after two steps, 2 its
#      Clone, 3 the Clone of a clone, 4 the Clone of a new system without a name;
#   2, method, step, time, position (3), velocity (3), rotation (4) and local angular velocity (3) of a free body added to the
#      Clone of stage 2, over 8 steps of 1/128 s; its solver and timestepper are set to the defaults of the type.
# The numbers of the enumerations are those of ChSolver::Type, ChTimestepper::Type and ChSystemSMC.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/system-copy.cpp" <<'CPP'
#include <iomanip>
#include <iostream>

#include "chrono/physics/ChContactContainerNSC.h"
#include "chrono/physics/ChLinkDistance.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/solver/ChIterativeSolver.h"
#include "chrono/timestepper/ChTimestepperHHT.h"

using namespace chrono;

template <class... T>
static void row(T... values) {
    const char* comma = "";
    ((std::cout << comma << double(values), comma = ","), ...);
    std::cout << '\n';
}

// ChSystem has no function that returns this member.
struct Peek : ChSystemNSC {
    static double recovery_speed(ChSystem& sys) { return sys.*(&Peek::max_penetration_recovery_speed); }
};

static void settings(ChSystem& sys, int method, int stage) {
    const std::string name = sys.GetName();
    const bool copy = name.size() >= 5 && name.substr(name.size() - 5) == "_copy";
    auto* nsc = dynamic_cast<ChSystemNSC*>(&sys);
    auto* smc = dynamic_cast<ChSystemSMC*>(&sys);
    // A new container leaves the member without a value (ChContactContainerNSC.cpp:23).
    const double bounce = nsc && stage == 1 ? std::static_pointer_cast<ChContactContainerNSC>(sys.GetContactContainer())->GetMinBounceSpeed() : 0.;
    auto hht = std::dynamic_pointer_cast<ChTimestepperHHT>(sys.GetTimestepper());
    const auto g = sys.GetGravitationalAcceleration();
    sys.Setup();
    row(1, method, stage, name.size(), copy ? 5 : 0, sys.GetChTime(), g.x(), g.y(), g.z(), sys.GetBodies().size(), sys.GetLinks().size(),
        int(sys.GetSolverType()), sys.GetSolver()->AsIterative()->GetMaxIterations(), int(sys.GetTimestepperType()),
        Peek::recovery_speed(sys), sys.IsSleepingAllowed(), sys.GetNumThreadsChrono(), sys.GetNumThreadsCollision(),
        sys.GetNumThreadsEigen(), bounce, smc && smc->UsingMaterialProperties(), smc ? int(smc->GetContactForceModel()) : 0,
        smc ? int(smc->GetAdhesionForceModel()) : 0, smc ? int(smc->GetTangentialDisplacementModel()) : 0,
        smc ? smc->GetSlipVelocityThreshold() : 0., smc ? smc->GetCharacteristicImpactVelocity() : 0., hht ? hht->GetAlpha() : 0.);
}

static std::shared_ptr<ChBody> free_body() {
    auto body = chrono_types::make_shared<ChBody>();
    body->SetMass(2.);
    body->SetInertiaXX(ChVector3d(0.1, 0.2, 0.3));
    body->SetPos(ChVector3d(1., 2., 3.));
    body->SetPosDt(ChVector3d(0.5, 0., -0.25));
    body->SetAngVelLocal(ChVector3d(1., -2., 0.5));
    return body;
}

int main() {
    std::cout << std::setprecision(17);
    for (int method = 0; method < 2; ++method) {
        auto sys = ChSystem::Create(method ? ChContactMethod::SMC : ChContactMethod::NSC);
        settings(*sys, method, 0);
        sys->SetName("scene");
        sys->SetGravitationalAcceleration(ChVector3d(0.5, -1., -9.));
        sys->SetNumThreads(3, 2, 4);
        sys->SetMaxPenetrationRecoverySpeed(0.25);
        sys->SetSleepingAllowed(true);
        if (method) {
            auto* smc = dynamic_cast<ChSystemSMC*>(sys.get());
            smc->UseMaterialProperties(false);
            smc->SetContactForceModel(ChSystemSMC::Hooke);
            smc->SetAdhesionForceModel(ChSystemSMC::AdhesionForceModel::DMT);
            smc->SetTangentialDisplacementModel(ChSystemSMC::None);
            smc->SetSlipVelocityThreshold(0.002);
            smc->SetCharacteristicImpactVelocity(3.);
        } else {
            dynamic_cast<ChSystemNSC*>(sys.get())->SetMinBounceSpeed(0.4);
        }
        sys->SetSolverType(method ? ChSolver::Type::BARZILAIBORWEIN : ChSolver::Type::PSOR);
        sys->GetSolver()->AsIterative()->SetMaxIterations(77);
        auto a = free_body(), b = free_body();
        sys->Add(a);
        sys->Add(b);
        auto link = chrono_types::make_shared<ChLinkDistance>();
        link->Initialize(a, b, true, ChVector3d(0.1, 0., 0.), ChVector3d(0., 0.2, 0.));
        sys->Add(link);
        sys->DoStepDynamics(1. / 128.);
        sys->DoStepDynamics(1. / 128.);
        if (method) {
            sys->SetTimestepperType(ChTimestepper::Type::HHT);
            std::static_pointer_cast<ChTimestepperHHT>(sys->GetTimestepper())->SetAlpha(-0.1);
        }
        settings(*sys, method, 1);
        std::unique_ptr<ChSystem> copy(sys->Clone());
        settings(*copy, method, 2);
        std::unique_ptr<ChSystem> again(copy->Clone());
        settings(*again, method, 3);
        std::unique_ptr<ChSystem> unnamed(ChSystem::Create(method ? ChContactMethod::SMC : ChContactMethod::NSC)->Clone());
        settings(*unnamed, method, 4);
        // The step of the replay is the default one of both methods.
        copy->SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
        copy->SetSleepingAllowed(false);
        auto body = free_body();
        copy->Add(body);
        for (int step = 1; step <= 8; ++step) {
            copy->DoStepDynamics(1. / 128.);
            const auto p = body->GetPos(), v = body->GetPosDt(), w = body->GetAngVelLocal();
            const auto q = body->GetRot();
            row(2, method, step, copy->GetChTime(), p.x(), p.y(), p.z(), v.x(), v.y(), v.z(), q.e0(), q.e1(), q.e2(), q.e3(), w.x(),
                w.y(), w.z());
        }
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/system-copy.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/system-copy"
"$out/system-copy" > "$out/system-copy.csv"
