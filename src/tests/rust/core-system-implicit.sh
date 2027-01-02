#!/usr/bin/env bash
# bash core-system-implicit.sh BUILD OUT. The implicit types of ChSystem::SetTimestepperType (EULER_IMPLICIT,
# EULER_IMPLICIT_PROJECTED, TRAPEZOIDAL, TRAPEZOIDAL_LINEARIZED, NEWMARK, HHT) on a ChSystemNSC without contacts.
# Scene 0 is a free spinning body, scene 1 a rod (ChLinkDistance) pendulum with an offset anchor and scene 2 a
# ChLinkTSDA from the ground to an offset point, all with steps of 0.01 s; scene 3 is the rod pendulum with steps of
# 0.02 s, HHT alpha -0.3 (SetAlpha), Newmark gamma 0.5 and beta 0.25 (SetGammaBeta), at most 3 Newton iterations and
# relative and absolute tolerances of 1e-6 (SetMaxIters, SetRelTolerance, SetAbsTolerances). Scenes 1 to 3 take their
# first step with EULER_IMPLICIT_LINEARIZED and then switch to the type, which starts from consistent accelerations
# and reactions; scene 0 starts with the type. Each scene and type has 20 steps of the type. Scenes 1 and 3 use
# ChSolverSparseQR, the direct solve of the rigid world; scenes 0 and 2 keep the PSOR solver of ChSystemNSC, exact
# without constraints. Each row: scene, ChTimestepper::Type value, step of the type, time, GetNumStepIterations,
# GetNumStepSetupCalls, GetNumStepSolveCalls, GetNumIterations, GetNumSetupCalls, GetNumSolveCalls and
# GetNumTerminated of the timestepper, position, quaternion (w x y z), velocity, angular velocity in world axes,
# acceleration and angular acceleration in world axes of the moving body. A step that throws (HHT at its smallest step
# size) ends its run with the row: scene, type, step, -1.
set -euo pipefail
build=$(realpath "${1:?Provide the shared Chrono_core build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/core-system-implicit.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChLinkDistance.h"
#include "chrono/physics/ChLinkTSDA.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono/timestepper/ChTimestepperHHT.h"
#include <cmath>
#include <iomanip>
#include <array>
#include <iostream>
#include <stdexcept>

using namespace chrono;
using T = ChTimestepper::Type;

// At constant unit speed the displacement also checks the duration used by the predictor.
// A clock correction after an overlong trial cannot satisfy this check.
static void CheckEndpoint(bool controlled, int warmup, double dt, int solves, double following) {
    ChSystemNSC sys;
    sys.SetGravitationalAcceleration({0, 0, 0});
    auto body = chrono_types::make_shared<ChBody>();
    body->SetMass(1);
    body->SetPosDt({1, 0, 0});
    sys.AddBody(body);
    sys.SetTimestepperType(T::HHT);
    auto hht = std::dynamic_pointer_cast<ChTimestepperHHT>(sys.GetTimestepper());
    hht->SetStepControl(controlled);
    for (int i = 0; i < warmup; ++i)
        sys.DoStepDynamics(0.01);
    double target = warmup * 0.01;
    auto check = [&](double interval, int expected) {
        target += interval;
        sys.DoStepDynamics(interval);
        if (!(std::abs(sys.GetChTime() - target) < 1e-12 && std::abs(body->GetPos().x() - target) < 1e-12 &&
              std::abs(body->GetPosDt().x() - 1) < 1e-12 && hht->GetNumStepSolveCalls() == expected))
            throw std::runtime_error("HHT missed the requested endpoint or changed its next proposal");
    };
    check(dt, controlled ? solves : 1);
    check(following, 1);
}

// One Newton correction per solve. Both the default and custom floors must allow recovery.
static void CheckGrowth(double first, double floor, double factor, int warmup, std::array<int, 4> solves) {
    ChSystemNSC sys;
    sys.SetGravitationalAcceleration(VNULL);
    auto body = chrono_types::make_shared<ChBody>();
    body->SetMass(1);
    body->SetPosDt({1, 0, 0});
    sys.AddBody(body);
    sys.SetTimestepperType(T::HHT);
    auto hht = std::dynamic_pointer_cast<ChTimestepperHHT>(sys.GetTimestepper());
    hht->SetMinStepSize(floor);
    hht->SetStepIncreaseFactor(factor);
    for (int i = 0; i < warmup; ++i)
        sys.DoStepDynamics(first);
    double target = warmup * first;
    for (int expected : solves) {
        target += 24 * first;
        sys.DoStepDynamics(24 * first);
        if (!(std::abs(sys.GetChTime() - target) < 1e-12 && std::abs(body->GetPos().x() - target) < 1e-12 &&
              std::abs(body->GetPosDt().x() - 1) < 1e-12 && hht->GetNumStepSolveCalls() == expected))
            throw std::runtime_error("HHT failed to recover from the minimum step");
    }
}

int main() {
    CheckGrowth(1e-10, 1e-10, 2, 5, {12, 6, 3, 3});
    CheckGrowth(0.001, 0.001, 2, 5, {12, 6, 3, 3});
    CheckGrowth(0.001, 0.0005, 2, 5, {12, 6, 3, 3});
    CheckGrowth(0.001, 0.001, 1.5, 5, {16, 11, 8, 5});
    CheckGrowth(0.001, 0.00025, 1.5, 5, {16, 11, 8, 5});
    CheckGrowth(0.001, 0.001, 2, 4, {24, 12, 6, 3});
    // An unchanged interval after the fifth success must preserve the streak.
    CheckGrowth(0.001, 0.001, 2, 6, {12, 6, 3, 3});
    for (bool controlled : {false, true}) {
        CheckEndpoint(controlled, 1, 0.025, 3, 0.01);
        CheckEndpoint(controlled, 1, 0.020, 2, 0.01);
        CheckEndpoint(controlled, 5, 0.002, 1, 0.002);
        CheckEndpoint(controlled, 5, 0.025, 2, 0.02);
        CheckEndpoint(controlled, 5, 0.020, 1, 0.02);
    }
    std::cout << std::setprecision(17);
    for (int scene : {0, 1, 2, 3}) {
        const double dt = scene == 3 ? 0.02 : 0.01;
        for (T type : {T::EULER_IMPLICIT, T::EULER_IMPLICIT_PROJECTED, T::TRAPEZOIDAL, T::TRAPEZOIDAL_LINEARIZED,
                       T::NEWMARK, T::HHT}) {
            ChSystemNSC sys;
            sys.SetGravitationalAcceleration({0, -9.81, 0});
            if (scene == 1 || scene == 3)
                sys.SetSolver(chrono_types::make_shared<ChSolverSparseQR>());
            auto ground = chrono_types::make_shared<ChBody>();
            ground->SetFixed(true);
            sys.AddBody(ground);
            auto body = chrono_types::make_shared<ChBody>();
            body->SetMass(scene == 0 ? 2 : 1.5);
            body->SetInertiaXX(scene == 0 ? ChVector3d(0.4, 0.7, 1.1) : ChVector3d(0.2, 0.3, 0.4));
            body->SetPos(scene == 2 ? ChVector3d(0, -1, 0) : ChVector3d(1, 0.5, 0));
            // SetRot keeps the quaternion derivative: set the angular velocity after it.
            body->SetRot(QuatFromAngleAxis(0.3, ChVector3d(1, 2, 3).GetNormalized()));
            body->SetPosDt(scene == 0 ? ChVector3d(1, 0.5, 0) : ChVector3d(0, 0, 0.5));
            body->SetAngVelParent(ChVector3d(1.5, -2, 3));
            sys.AddBody(body);
            if (scene == 1 || scene == 3) {
                auto rod = chrono_types::make_shared<ChLinkDistance>();
                rod->Initialize(ground, body, false, ChVector3d(0, 0, 0), body->TransformPointLocalToParent({-0.2, 0.1, 0}));
                sys.AddLink(rod);
            } else if (scene == 2) {
                auto spring = chrono_types::make_shared<ChLinkTSDA>();
                spring->Initialize(ground, body, true, ChVector3d(0, 0, 0), ChVector3d(0.1, 0, 0.05));
                spring->SetSpringCoefficient(50);
                spring->SetDampingCoefficient(0.5);
                spring->SetRestLength(0.8);
                sys.AddLink(spring);
            }
            if (scene != 0)
                sys.DoStepDynamics(dt);
            sys.SetTimestepperType(type);
            auto implicit = std::dynamic_pointer_cast<ChTimestepperImplicit>(sys.GetTimestepper());
            if (!implicit)
                throw std::runtime_error("Not an implicit timestepper");
            if (scene == 3) {
                implicit->SetMaxIters(3);
                implicit->SetRelTolerance(1e-6);
                implicit->SetAbsTolerances(1e-6);
                if (auto hht = std::dynamic_pointer_cast<ChTimestepperHHT>(sys.GetTimestepper()))
                    hht->SetAlpha(-0.3);
                if (auto newmark = std::dynamic_pointer_cast<ChTimestepperNewmark>(sys.GetTimestepper()))
                    newmark->SetGammaBeta(0.5, 0.25);
            }
            for (int step = 1; step <= 20; ++step) {
                try {
                    if (!sys.DoStepDynamics(dt))
                        throw std::runtime_error("Step failed");
                } catch (const std::runtime_error&) {
                    std::cout << scene << ',' << static_cast<int>(type) << ',' << step << ",-1\n";
                    break;
                }
                std::cout << scene << ',' << static_cast<int>(type) << ',' << step << ',' << sys.GetChTime() << ','
                          << implicit->GetNumStepIterations() << ',' << implicit->GetNumStepSetupCalls() << ','
                          << implicit->GetNumStepSolveCalls() << ',' << implicit->GetNumIterations() << ','
                          << implicit->GetNumSetupCalls() << ',' << implicit->GetNumSolveCalls() << ','
                          << implicit->GetNumTerminated();
                auto q = body->GetRot();
                for (const auto& v : {body->GetPos()})
                    std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
                std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
                for (const auto& v : {body->GetPosDt(), body->GetAngVelParent(), body->GetPosDt2(), body->GetAngAccParent()})
                    std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
                std::cout << '\n';
            }
        }
    }
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$build" -isystem "$eigen" \
    "$tmp/reference.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/core-system-implicit.csv"
