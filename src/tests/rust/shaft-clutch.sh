#!/usr/bin/env bash
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
# Usage: bash shaft-clutch.sh BUILD OUT. Headerless rows in cpp.csv:
# direct solver flag, step, torque A/B, requested pedal, disabled, backward,
# forward, nominal limit, actual modulation, angle/speed/acceleration for A
# then B, relative angle/speed/acceleration, sliding flag, reaction A/B,
# cumulative signed work and nominal scalar constraint count. Chrono can
# retain a stale reaction while disabled. Keep the raw getter columns but
# use zero transmitted torque for momentum and work in those steps.
tmp=$(mktemp -d)
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/clutch.cpp" <<'CPP'
#include <cmath>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
#include "chrono/physics/ChShaftsClutch.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/solver/ChSolverPSOR.h"

using namespace chrono;
static void run(bool direct) {
    ChSystemNSC sys;
    if (direct) {
        sys.SetSolverType(ChSolver::Type::SPARSE_QR);
    } else {
        auto solver = std::make_shared<ChSolverPSOR>();
        solver->SetMaxIterations(100);
        solver->SetTolerance(1e-12);
        solver->SetOmega(1.);
        sys.SetSolver(solver);
    }
    sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
    auto a=std::make_shared<ChShaft>();
    auto b=std::make_shared<ChShaft>();
    a->SetInertia(2.);
    b->SetInertia(.5);
    a->SetPos(.375);
    b->SetPos(-.125);
    a->SetPosDt(.25);
    b->SetPosDt(-.125);
    sys.AddShaft(a);
    sys.AddShaft(b);
    auto clutch=std::make_shared<ChShaftsClutch>();
    if (!clutch->Initialize(a,b)) throw std::runtime_error("invalid clutch");
    sys.Add(clutch);
    const double dt=1./128.;
    double work=0;
    for (int step=1;step<=96;step++) {
        if (step==5) clutch->SetTorqueLimit(-4.);
        if (step==17) clutch->SetTorqueLimit(-1.5, 6.);
        if (step==41) clutch->SetTorqueLimit(0., 3.);
        if (step==65) clutch->SetTorqueLimit(-5., 0.);
        if (step==81) clutch->SetTorqueLimit(8.);
        const double pedal=step<=2 ? -.25 : step<=8 ? .5 : step<=40 ? 1.25 : step<=48 ? .75 : 1.;
        clutch->SetModulation(pedal);
        const bool disabled=step>=57 && step<=60;
        clutch->SetDisabled(disabled);
        a->SetAppliedLoad(step<=16 ? -2. : step<=32 ? 12. : step<=56 ? -16. : step<=74 ? 24. : -6.);
        b->SetAppliedLoad(step<=16 ? .5 : step<=32 ? -1. : step<=56 ? 2. : step<=74 ? -2. : .25);
        const double old=clutch->GetSlippage();
        const double wa=a->GetPosDt(), wb=b->GetPosDt();
        if (!sys.DoStepDynamics(dt)) throw std::runtime_error("step failed");
        const double transmitted = disabled ? 0. : clutch->GetReaction1();
        work+=transmitted*(clutch->GetSlippage()-old);
        if (std::abs(2.*(a->GetPosDt()-wa)/dt-a->GetAppliedLoad()-transmitted)>1e-9 ||
            std::abs(.5*(b->GetPosDt()-wb)/dt-b->GetAppliedLoad()+transmitted)>1e-9)
            throw std::runtime_error("torque balance failed at step "+std::to_string(step));
        std::cout<<direct<<','<<step<<','<<a->GetAppliedLoad()<<','<<b->GetAppliedLoad()<<','<<pedal<<','<<disabled
                 <<','<<clutch->GetTorqueLimitB()<<','<<clutch->GetTorqueLimitF()<<','<<clutch->GetTorqueLimit()
                 <<','<<clutch->GetModulation();
        for (auto s : {a,b}) std::cout<<','<<s->GetPos()<<','<<s->GetPosDt()<<','<<s->GetPosDt2();
        std::cout<<','<<clutch->GetSlippage()<<','<<clutch->GetSlippageDt()<<','<<clutch->GetSlippageDt2()
                 <<','<<clutch->IsSlipping()<<','<<clutch->GetReaction1()<<','<<clutch->GetReaction2()
                 <<','<<work<<','<<clutch->GetNumConstraintsBilateral()<<'\n';
    }
}
int main() {
    std::cout<<std::setprecision(17);
    run(false);
    run(true);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" "$tmp/clutch.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/clutch"
"$tmp/clutch" > "$out/cpp.csv"
