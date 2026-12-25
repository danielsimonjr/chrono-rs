#!/usr/bin/env bash
# Usage: bash shaft-freewheel.sh BUILD OUT
# ChShaftsFreewheel between two free shafts (inertias 2 and 3 kg m^2), with a converged ChSolverPSOR, so that the
# freewheel is the one-sided row of a variational inequality (IsEngaged false, as the class documents for a VI solver),
# and EULER_IMPLICIT_LINEARIZED with dt = 1e-3 s. Shaft A takes s (40 sin(2 pi t / 0.6) - 10) N m (s = -1 in case 1,
# 1 otherwise; the same sign rule in case 5) and shaft B -1 N m, so the freewheel runs free, engages on a tooth, drags B and runs free again. Cases:
#  0: default (24 teeth, free forward, phase 0), A at 1 rad/s
#  1: SetRatchetingModeTeeth(16), SetPhase(0.05), SetFreeBackward, A at -1 rad/s
#  2: SetJammingMode, free forward, A at 1 rad/s
#  3: SetRatchetingModeStep(0.5), SetPhase(-0.2), free forward, A at angle 0.3 rad and 0.5 rad/s
#  4: case 0, but A is set back by 0.4 rad after step 500, past the last tooth: the recovery is limited to 0.6 rad/s
#  5: case 4 mirrored: SetFreeBackward, A at -1 rad/s, A set forward by 0.4 rad after step 500
#  6: SetRatchetingModeStep(0.1), SetPhase(0.1), A at rest at 0.3 rad: the compiled floor of GetLastTooth gives 0.2 rad
# Headerless cpp.csv, one row before the first step and then after step 1 and every 10th of 1200 steps: case, step,
# time, angle A, angle B, speed A, speed B, GetReaction1, GetReaction2, GetConstraintViolation,
# GetMaxReachedRelativeRotation, GetCurrentTeethVane, IsEngaged, GetRatchetingStep, IsModeJamming, IsModeRatcheting,
# IsFreeForward, GetPhase, GetNumConstraintsBilateral.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/shaft-freewheel.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <cmath>
#include <iomanip>
#include <iostream>
#include "chrono/physics/ChShaftsFreewheel.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/solver/ChSolverPSOR.h"

using namespace chrono;

int main() {
    std::cout << std::setprecision(17);
    const double dt = 1e-3;
    for (int id = 0; id < 7; id++) {
        ChSystemNSC sys;
        auto solver = chrono_types::make_shared<ChSolverPSOR>();
        solver->SetMaxIterations(5000);
        solver->SetTolerance(1e-15);
        sys.SetSolver(solver);
        sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
        auto a = chrono_types::make_shared<ChShaft>();
        auto b = chrono_types::make_shared<ChShaft>();
        a->SetInertia(2);
        b->SetInertia(3);
        const double sign = id == 1 || id == 5 ? -1 : 1;
        a->SetPosDt(id == 3 ? 0.5 : id == 6 ? 0 : sign);
        if (id == 3 || id == 6) a->SetPos(0.3);
        sys.AddShaft(a);
        sys.AddShaft(b);
        auto wheel = chrono_types::make_shared<ChShaftsFreewheel>();
        if (id == 1) {
            wheel->SetRatchetingModeTeeth(16);
            wheel->SetPhase(0.05);
            wheel->SetFreeBackward();
        } else if (id == 2) {
            wheel->SetJammingMode();
        } else if (id == 3) {
            wheel->SetRatchetingModeStep(0.5);
            wheel->SetPhase(-0.2);
        } else if (id == 5) {
            wheel->SetFreeBackward();
        } else if (id == 6) {
            wheel->SetRatchetingModeStep(0.1);
            wheel->SetPhase(0.1);
        }
        wheel->Initialize(a, b);
        sys.Add(wheel);
        ChPhysicsItem& item = *wheel;
        auto row = [&](int step) {
            std::cout << id << ',' << step << ',' << sys.GetChTime() << ',' << a->GetPos() << ',' << b->GetPos() << ','
                      << a->GetPosDt() << ',' << b->GetPosDt() << ',' << wheel->GetReaction1() << ','
                      << wheel->GetReaction2() << ',' << wheel->GetConstraintViolation() << ','
                      << wheel->GetMaxReachedRelativeRotation() << ',' << wheel->GetCurrentTeethVane() << ','
                      << wheel->IsEngaged() << ',' << wheel->GetRatchetingStep() << ',' << wheel->IsModeJamming() << ','
                      << wheel->IsModeRatcheting() << ',' << wheel->IsFreeForward() << ',' << wheel->GetPhase() << ','
                      << item.GetNumConstraintsBilateral() << '\n';
        };
        row(0);
        for (int step = 1; step <= 1200; step++) {
            if (step == 501 && (id == 4 || id == 5))
                a->SetPos(a->GetPos() - sign * 0.4);
            a->SetAppliedLoad(sign * (40 * std::sin(CH_2PI * sys.GetChTime() / 0.6) - 10));
            b->SetAppliedLoad(-1);
            sys.DoStepDynamics(dt);
            if (step == 1 || step % 10 == 0)
                row(step);
        }
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$build" -isystem "$eigen" \
    "$tmp/reference.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/cpp.csv"
