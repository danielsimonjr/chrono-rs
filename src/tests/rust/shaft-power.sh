#!/usr/bin/env bash
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
# BUILD OUT emits cpp.csv. Columns: case, step, time, throttle, three loads,
# angle/speed/acceleration per shaft, crank relative speed, drive reactions,
# loss reactions, backward, speed ratio, slip, three converter reactions,
# reverse flow, wrong impeller direction. All quantities at step end.
tmp=$(mktemp -d)
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/power.cpp" <<'CPP'
#include <array>
#include <iomanip>
#include <initializer_list>
#include <iostream>
#include <memory>
#include <stdexcept>
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChShaftsThermalEngine.h"
#include "chrono/physics/ChShaftsTorqueConverter.h"
#include "chrono/functions/ChFunctionInterp.h"

using namespace chrono;

std::shared_ptr<ChFunctionInterp> curve(std::initializer_list<std::array<double,2>> samples) {
    auto f = std::make_shared<ChFunctionInterp>();
    for (auto [x,y] : samples)
        f->AddPoint(x,y);
    return f;
}

void run(int trial) {
    ChSystemNSC sys;
    sys.SetSolverType(ChSolver::Type::SPARSE_QR);
    sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
    auto pump = std::make_shared<ChShaft>();
    auto turbine = std::make_shared<ChShaft>();
    auto stator = std::make_shared<ChShaft>();
    pump->SetInertia(2.);
    turbine->SetInertia(1.);
    stator->SetInertia(4.);
    pump->SetPosDt(trial ? -2 : 10);
    turbine->SetPosDt(trial ? 10 : 2);
    stator->SetPosDt(2.);
    const auto shafts = {pump, turbine, stator};
    for (auto s : shafts)
        sys.AddShaft(s);

    auto engine = std::make_shared<ChShaftsThermalEngine>();
    auto brake = std::make_shared<ChShaftsThermalEngine>();
    auto tc = std::make_shared<ChShaftsTorqueConverter>();
    if (!engine->Initialize(pump,stator) || !brake->Initialize(pump,stator) ||
        !tc->Initialize(pump,turbine,stator))
        throw std::runtime_error("invalid shafts");
    engine->SetTorqueCurve(curve({{-12,-3},{0,10},{8,16},{16,0}}));
    brake->SetTorqueCurve(curve({{-8,2},{0,0},{16,-4}}));
    tc->SetCurveCapacityFactor(curve({{0,4},{.5,5},{1,8}}));
    tc->SetCurveTorqueRatio(curve({{0,2},{.5,1.5},{1,1}}));
    sys.Add(engine);
    sys.Add(brake);
    sys.Add(tc);
    for (int n = 1; n <= 128; ++n) {
        if (n == 13)
            tc->SetCurveTorqueRatio(curve({{0,2.25},{.75,1.125},{1,1}}));
        if (n == 25)
            tc->SetCurveCapacityFactor(curve({{0,3.5},{.25,5},{1,7}}));
        if (n == 37)
            engine->SetTorqueCurve(curve({{-8,2},{0,12},{16,4}}));
        if (n == 49)
            brake->SetTorqueCurve(curve({{-12,3},{0,0},{12,-6}}));
        if (n == 97)
            brake->SetTorqueCurve(curve({{0,0}}));
        engine->SetThrottle(n <= 32 ? .75 : n <= 64 ? 0. : n <= 96 ? .5 : 1.);
        pump->SetAppliedLoad(n <= 32 ? (trial ? 48 : 10) : n <= 80 ? -64 : 64);
        turbine->SetAppliedLoad(n <= 48 ? 40 : n <= 96 ? -64 : 16);
        stator->SetAppliedLoad(n <= 64 ? 8 : -8);
        sys.ForceUpdate();
        sys.DoStepDynamics(1./128);
        std::cout << trial << ',' << n << ',' << sys.GetChTime() << ',' << engine->GetThrottle();
        for (auto s : shafts)
            std::cout << ',' << s->GetAppliedLoad();
        for (auto s : shafts)
            std::cout << ',' << s->GetPos() << ',' << s->GetPosDt() << ',' << s->GetPosDt2();
        std::cout << ',' << engine->GetRelativePosDt() << ',' << engine->GetReaction1() << ',' << engine->GetReaction2()
                  << ',' << brake->GetReaction1() << ',' << brake->GetReaction2() << ',' << engine->IsRotatingBackward()
                  << ',' << tc->GetSpeedRatio() << ',' << tc->GetSlippage() << ',' << tc->GetTorqueReactionOnInput()
                  << ',' << tc->GetTorqueReactionOnOutput() << ',' << tc->GetTorqueReactionOnStator()
                  << ',' << tc->StateWarningReverseFlow() << ',' << tc->StateWarningWrongImpellerDirection() << '\n';
    }
}

int main() {
    std::cout << std::setprecision(17);
    run(0);
    run(1);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" "$tmp/power.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/power"
"$tmp/power" > "$out/cpp.csv"
