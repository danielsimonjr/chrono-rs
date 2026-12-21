#!/usr/bin/env bash
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
# ChShaftsMotorSpeed, Position and Load with changing motion laws. BUILD OUT
# writes cpp.csv: mode, step, time, external torques A/B, angle/speed/accel
# each A/B, relative angle/speed/accel, turns, wrapped angle, motor load,
# reactions A/B, offset, current function value and derivative, position error.
tmp=$(mktemp -d)
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/motor.cpp" <<'CPP'
#include <cmath>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChShaftsMotorSpeed.h"
#include "chrono/physics/ChShaftsMotorPosition.h"
#include "chrono/physics/ChShaftsMotorLoad.h"
#include "chrono/functions/ChFunctionConst.h"
#include "chrono/functions/ChFunctionRamp.h"
#include "chrono/functions/ChFunctionSine.h"
#include <type_traits>

using namespace chrono;

template<class Motor> void run(int kind) {
    ChSystemNSC sys;
    sys.SetSolverType(ChSolver::Type::SPARSE_QR);
    sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
    auto a=std::make_shared<ChShaft>();
    auto b=std::make_shared<ChShaft>();
    a->SetInertia(2.);
    b->SetInertia(.5);
    a->SetPos(-7.);
    b->SetPos(.125);
    a->SetPosDt(.25);
    b->SetPosDt(-.125);
    sys.AddShaft(a);
    sys.AddShaft(b);
    auto motor=std::make_shared<Motor>();
    if (!motor->Initialize(a,b)) throw std::runtime_error("invalid motor");
    sys.Add(motor);
    constexpr bool speed=std::is_same_v<Motor, ChShaftsMotorSpeed>;
    constexpr bool position=std::is_same_v<Motor, ChShaftsMotorPosition>;
    for (int step=1;step<=96;++step) {
        if (step==1 || step==41 || step==65) {
            std::shared_ptr<ChFunction> command;
            if (step==1) command=std::make_shared<ChFunctionSine>(position ? .5 : 4.,1.,.25,speed ? 11. : 0.);
            if (step==41) command=std::make_shared<ChFunctionRamp>(position ? -1. : 4.,position ? 4. : -12.);
            if (step==65) command=std::make_shared<ChFunctionConst>(position ? .75 : -8.);
            if constexpr (speed) motor->SetSpeedFunction(command);
            else if constexpr (position) motor->SetPositionFunction(command);
            else motor->SetLoadFunction(command);
        }
        if constexpr (speed) {
            if (step==9) motor->AvoidDrift(false);
            if (step==25) motor->AvoidDrift(true);
        }
        if constexpr (speed || position) {
            if (step==1) motor->SetOffset(-7.125);
            if (step==17) motor->SetOffset(-7.0625);
        }
        a->SetAppliedLoad(step<=48 ? 1.25 : -2);
        b->SetAppliedLoad(step<=48 ? -2 : 3.);
        sys.ForceUpdate();
        sys.DoStepDynamics(1./128);
        double time=sys.GetChTime(),offset=0,violation=0;
        std::shared_ptr<ChFunction> command;
        if constexpr (speed || position) offset=motor->GetOffset();
        if constexpr (speed) command=motor->GetSpeedFunction();
        else if constexpr (position) {
            command=motor->GetPositionFunction();
            violation=motor->GetConstraintViolation();
        } else command=motor->GetLoadFunction();
        std::cout << kind << ',' << step << ',' << time << ',' << a->GetAppliedLoad() << ',' << b->GetAppliedLoad();
        for (const auto& s:{a,b}) std::cout << ',' << s->GetPos() << ',' << s->GetPosDt() << ',' << s->GetPosDt2();
        std::cout << ',' << motor->GetMotorPos() << ',' << motor->GetMotorPosDt()
                  << ',' << motor->GetMotorPosDt2() << ',' << motor->GetMotorNumTurns()
                  << ',' << motor->GetMotorAngleWrapped() << ',' << motor->GetMotorLoad()
                  << ',' << motor->GetReaction1() << ',' << motor->GetReaction2() << ',' << offset
                  << ',' << command->GetVal(time) << ',' << command->GetDer(time) << ',' << violation << '\n';
    }
}

int main() {
    std::cout << std::setprecision(17);
    run<ChShaftsMotorSpeed>(0);
    run<ChShaftsMotorPosition>(1);
    run<ChShaftsMotorLoad>(2);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" "$tmp/motor.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/motor"
"$tmp/motor" > "$out/cpp.csv"
