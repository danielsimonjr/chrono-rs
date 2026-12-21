#!/usr/bin/env bash
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
# Usage: bash shaft-gearbox.sh BUILD OUT. Headerless cpp.csv columns:
# angled flag, step, time, loads A/B, ratio, input and output directions
# (output zero for coaxial), angle and speed A then B, quaternion wxyz,
# world spin, local spin, reactions A/B, local housing reaction xyz,
# input power consumed, output power delivered, power delivered to truss.
tmp=$(mktemp -d)
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/gearbox.cpp" <<'CPP'
#include <cmath>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <type_traits>
#include "chrono/physics/ChShaftsGearbox.h"
#include "chrono/physics/ChShaftsGearboxAngled.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChBody.h"

using namespace chrono;

void xyz(ChVector3d v) {
    std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
}

template<class Gearbox>
void run() {
    constexpr bool angled = std::is_same_v<Gearbox, ChShaftsGearboxAngled>;
    ChSystemNSC sys;
    sys.SetSolverType(ChSolver::Type::SPARSE_QR);
    sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
    sys.SetGravitationalAcceleration(VNULL);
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
    auto truss = std::make_shared<ChBody>();
    truss->SetMass(3);
    truss->SetInertiaXX({2,3,4});
    truss->SetRot({.8,0,.6,0});
    truss->SetAngVelParent({.25,-.125,.5});
    sys.AddBody(truss);
    auto slot = truss->AddAccumulator();
    truss->AccumulateTorque(slot, {.5,-.25,1}, true);
    auto gear = std::make_shared<Gearbox>();
    ChVector3d input = VECT_X, output = VECT_Y;
    if constexpr (angled)
        gear->Initialize(a,b,truss,input,output);
    else
        gear->Initialize(a,b,truss,input);
    sys.Add(gear);
    for (int step=1; step<=64; ++step) {
        if (step==9) gear->SetTransmissionRatio(-.75);
        if (step==25) gear->SetTransmissionRatio(1);
        if (step==41) gear->SetTransmissionRatio(.2);
        if (step==49) gear->SetTransmissionRatio(1.25);
        if (step==17 || step==33 || step==57) {
            ChVector3d axis = step==17 ? ChVector3d(2,3,-6)
                             : step==33 ? ChVector3d(-2,1,2) : VECT_X;
            if constexpr (angled) {
                if (step==33) gear->SetShaftDirection2(axis);
                else gear->SetShaftDirection1(axis);
            } else {
                gear->SetShaftDirection(axis);
            }
        }
        double ta = step<=32 ? 4 : -2;
        double tb = step<=32 ? -1 : 3;
        a->SetAppliedLoad(ta);
        b->SetAppliedLoad(tb);
        sys.ForceUpdate();
        sys.DoStepDynamics(1./128);
        std::cout << angled << ',' << step << ',' << sys.GetChTime() << ',' << ta << ',' << tb
                  << ',' << gear->GetTransmissionRatio();
        if constexpr (angled) {
            xyz(gear->GetShaftDirection1());
            xyz(gear->GetShaftDirection2());
        } else {
            xyz(gear->GetShaftDirection());
            xyz(VNULL);
        }
        auto q = truss->GetRot();
        std::cout << ',' << a->GetPos() << ',' << a->GetPosDt()
                  << ',' << b->GetPos() << ',' << b->GetPosDt()
                  << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
        xyz(truss->GetAngVelParent());
        xyz(truss->GetAngVelLocal());
        std::cout << ',' << gear->GetReaction1() << ',' << gear->GetReaction2();
        xyz(gear->GetTorqueReactionOnBody());
        std::cout << ',' << -gear->GetReaction1()*a->GetPosDt()
                  << ',' << gear->GetReaction2()*b->GetPosDt()
                  << ',' << Vdot(gear->GetTorqueReactionOnBody(),truss->GetAngVelLocal()) << '\n';
    }
}

int main() {
    std::cout << std::setprecision(17);
    run<ChShaftsGearbox>();
    run<ChShaftsGearboxAngled>();
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" "$tmp/gearbox.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/gearbox"
"$tmp/gearbox" > "$out/cpp.csv"
