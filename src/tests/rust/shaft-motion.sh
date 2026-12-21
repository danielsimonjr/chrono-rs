#!/usr/bin/env bash
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
# Usage: bash shaft-motion.sh BUILD OUT. Headerless cpp.csv fields:
# step, system time, load, inertia, angle, speed, acceleration, fixed,
# sleeping allowed, sleeping, active, TrySleeping return value (-1 if not
# called), speed and acceleration before step, position before step.
tmp=$(mktemp -d)
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/motion.cpp" <<'CPP'
#include <cmath>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
#include "chrono/physics/ChShaft.h"
#include "chrono/physics/ChSystemNSC.h"

using namespace chrono;
int main() {
    std::cout << std::setprecision(17);
    ChSystemNSC sys;
    sys.SetSolverType(ChSolver::Type::SPARSE_QR);
    sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
    auto rotor = std::make_shared<ChShaft>();
    auto free = std::make_shared<ChShaft>();
    sys.AddShaft(rotor);
    sys.AddShaft(free);  // keeps an active DOF while the test rotor is asleep
    rotor->SetInertia(2);
    rotor->SetPos(.25);
    rotor->SetPosDt(.375);
    rotor->SetPosDt2(-3);
    rotor->SetMaxSpeed(.45f);
    rotor->SetLimitSpeed(true);
    rotor->SetSleepMinSpeed(.125f);
    rotor->SetSleepTime(3.f/64);
    for (int step=1; step<=64; ++step) {
        if (step==9) rotor->SetInertia(.5);
        if (step==16) {
            rotor->SetPosDt(-5);
            rotor->ClampSpeed();
        }
        if (step==18) rotor->SetLimitSpeed(false);
        if (step==21) rotor->ForceToRest();
        if (step==29) rotor->SetSleeping(false);
        if (step==30) rotor->SetSleepingAllowed(false);
        if (step==33) rotor->SetSleeping(true);
        if (step==36) rotor->SetSleeping(false);
        if (step==38) rotor->SetFixed(true);
        if (step==41) rotor->SetFixed(false);
        if (step==43) {
            rotor->SetPos(-.75);
            rotor->SetInertia(1);
            rotor->SetLimitSpeed(true);
            rotor->SetMaxSpeed(.25f);
        }
        if (step==48) {
            rotor->SetSleepingAllowed(true);
            rotor->SetPosDt(.125);
        }
        if (step==49) rotor->SetPosDt(.0625);
        if (step==57) rotor->SetSleeping(false);
        if (step==60) rotor->ForceToRest();
        rotor->SetAppliedLoad(step<=8 ? 8 : step<=20 ? -6 : step<=25 ? 0 :
                              step<=47 ? 2 : step<=55 ? 0 : -4);
        const double speed=rotor->GetPosDt();
        const double accel=rotor->GetPosDt2();
        const double angle=rotor->GetPos();
        sys.ForceUpdate();
        sys.DoStepDynamics(1./64);
        const int tried=(step>=19 && step<=32) || (step>=48 && step<=55) ?
                        int(rotor->TrySleeping()) : -1;
        std::cout << step << ',' << sys.GetChTime() << ',' << rotor->GetAppliedLoad()
                  << ',' << rotor->GetInertia() << ',' << rotor->GetPos()
                  << ',' << rotor->GetPosDt() << ',' << rotor->GetPosDt2()
                  << ',' << rotor->IsFixed() << ',' << rotor->IsSleepingAllowed()
                  << ',' << rotor->IsSleeping() << ',' << rotor->IsActive()
                  << ',' << tried << ',' << speed << ',' << accel << ',' << angle << '\n';
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" "$tmp/motion.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/motion"
"$tmp/motion" > "$out/cpp.csv"
