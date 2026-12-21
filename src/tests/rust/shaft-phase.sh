#!/usr/bin/env bash
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
# Usage: bash shaft-phase.sh BUILD OUT. Headerless cpp.csv columns:
# case (0 rigid gear, 1 gear switching modes, 2 planetary, 3 compliant start), step, time,
# A/B/C torque commands, angle/speed each A/B/C, three ratio weights,
# equivalent ordinary ratio, three signed reactions, phase violation,
# speed residual, tangential force at 0.25 m, stiffness, damping, compliant.
# The third shaft is unattached for two-port gears.
tmp=$(mktemp -d)
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/phase.cpp" <<'CPP'
#include <cmath>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
#include "chrono/physics/ChShaftsGear.h"
#include "chrono/physics/ChShaftsPlanetary.h"
#include "chrono/physics/ChSystemNSC.h"

using namespace chrono;

void run(int kind) {
    ChSystemNSC sys;
    sys.SetSolverType(ChSolver::Type::SPARSE_QR);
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
    auto c=std::make_shared<ChShaft>();
    c->SetInertia(1.25);
    c->SetPos(.5);
    c->SetPosDt(-.5);
    sys.AddShaft(c);
    auto pair=std::make_shared<ChShaftsGear>();
    auto triple=std::make_shared<ChShaftsPlanetary>();
    if (kind==2) {
        triple->Initialize(a,b,c);
        sys.Add(triple);
    } else {
        pair->Initialize(a,b);
        sys.Add(pair);
    }
    for (int step=1;step<=64;step++) {
        if (kind==2) {
            if (step==5) triple->SetTransmissionRatioOrdinary(-.5);
            if (step==9) triple->AvoidPhaseDrift(false);
            if (step==12) triple->SetTransmissionRatios(-2,1,1);
            if (step==17) triple->SetDisabled(true);
            if (step==25) triple->SetDisabled(false);
            if (step==29) triple->AvoidPhaseDrift(true);
            if (step==37) triple->SetTransmissionRatios(3,-2,.5);
            if (step==49) triple->SetTransmissionRatioOrdinary(.75);
        } else {
            if (step==5) pair->SetTransmissionRatio(-.5);
            if (step==9) pair->AvoidPhaseDrift(false);
            if (step==12) pair->SetTransmissionRatio(1.5);
            if (step==20) pair->AvoidPhaseDrift(true);
            if (step==33) pair->SetTransmissionRatio(-.75);
            if (step==53) pair->SetTransmissionRatio(.25);
            if (kind==3 && step==1) pair->SetCompliant(true,64,1);
            if (kind==1) {
                if (step==25) pair->SetCompliant(true,128,2);
                if (step==29) pair->SetTorsionalStiffness(256);
                if (step==37) pair->SetTeethStiffnessTangential(1024,.25);
                if (step==41) pair->SetTorsionalDamping(1.);
                if (step==49) pair->SetRigid();
                if (step==57) pair->SetCompliant(false,512,.5);
            }
        }
        a->SetAppliedLoad(step<=32 ? 4 : -2);
        b->SetAppliedLoad(step<=32 ? -1 : 3);
        c->SetAppliedLoad(step<=32 ? .5 : -.75);
        sys.ForceUpdate();
        sys.DoStepDynamics(1./128);
        std::cout << kind << ',' << step << ',' << sys.GetChTime();
        for (const auto& s : {a,b,c}) std::cout << ',' << s->GetAppliedLoad();
        for (const auto& s : {a,b,c}) std::cout << ',' << s->GetPos() << ',' << s->GetPosDt();
        if (kind==2) {
            double x=triple->GetTransmissionR1(), y=triple->GetTransmissionR2(), z=triple->GetTransmissionR3();
            std::cout << ',' << x << ',' << y << ',' << z << ',' << triple->GetTransmissionRatioOrdinary()
                      << ',' << triple->GetReaction1() << ',' << triple->GetReaction2()
                      << ',' << triple->GetTorqueReactionOn3()
                      << ',' << x*(a->GetPos()-.375)+y*(b->GetPos()+.125)+z*(c->GetPos()-.5)
                      << ',' << x*triple->GetSpeedShaft1()+y*triple->GetSpeedShaft2()+z*triple->GetSpeedShaft3()
                      << ",0,0,0,0\n";
        } else {
            if (pair->GetNumConstraintsBilateral()!=1) throw std::runtime_error("gear constraint count");
            double r=pair->GetTransmissionRatio();
            std::cout << ',' << r << ",-1,0," << r
                      << ',' << pair->GetReaction1() << ',' << pair->GetReaction2() << ",0"
                      << ',' << pair->GetConstraintViolation() << ',' << r*a->GetPosDt()-b->GetPosDt()
                      << ',' << pair->GetContactForceTangential(.25)
                      << ',' << pair->GetTorsionalStiffness() << ',' << pair->GetTorsionalDamping()
                      << ',' << pair->IsCompliant() << '\n';
        }
    }
}

int main() {
    std::cout << std::setprecision(17);
    for (int kind=0; kind<4; ++kind) run(kind);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" "$tmp/phase.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/phase"
"$tmp/phase" > "$out/cpp.csv"
