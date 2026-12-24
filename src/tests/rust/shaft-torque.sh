#!/usr/bin/env bash
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
# Usage: bash shaft-torque.sh BUILD OUT. Headerless cpp.csv records:
# fixed C, step, time, stiffness, damping, external A, spring torque at
# step start, applied torque B-C, angle/speed/acceleration each A/B/C,
# relative angle/speed/acceleration and current reactions for each pair.
tmp=$(mktemp -d)
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/torque.cpp" <<'CPP'
#include <cmath>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
#include "chrono/physics/ChShaftsTorsionSpring.h"
#include "chrono/physics/ChShaftsAppliedTorque.h"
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
    c->SetPosDt(kind ? 0 : -.5);
    c->SetFixed(kind);
    sys.AddShaft(c);
    auto spring=std::make_shared<ChShaftsTorsionSpring>();
    auto torque=std::make_shared<ChShaftsAppliedTorque>();
    spring->Initialize(a,b);
    torque->Initialize(b,c);
    sys.Add(spring);
    sys.Add(torque);
    if (spring->GetNumConstraintsBilateral() || torque->GetNumConstraintsBilateral())
        throw std::runtime_error("unexpected bilateral constraint");
    for (int step=1;step<=96;step++) {
        if (step==2) spring->SetTorsionalStiffness(64);
        if (step==13) spring->SetTorsionalDamping(1.5);
        if (step==33) spring->SetTorsionalStiffness(0);
        if (step==49) spring->SetTorsionalStiffness(128);
        if (step==65) spring->SetTorsionalDamping(0);
        if (step==81) spring->SetTorsionalDamping(4);
        torque->SetTorque(step<=24 ? 2.5 : step<=56 ? -4.25 : step<=80 ? 1.25 : 0);
        a->SetAppliedLoad(step<=48 ? 1.25 : -2);
        const double k=spring->GetTorsionalStiffness(), d=spring->GetTorsionalDamping();
        const double initial=-(k*spring->GetRelativePos()+d*spring->GetRelativePosDt());
        sys.ForceUpdate();
        sys.DoStepDynamics(1./128);
        std::cout << kind << ',' << step << ',' << sys.GetChTime() << ',' << k << ',' << d
                  << ',' << a->GetAppliedLoad() << ',' << initial << ',' << torque->GetTorque();
        for (const auto& s : {a,b,c})
            std::cout << ',' << s->GetPos() << ',' << s->GetPosDt() << ',' << s->GetPosDt2();
        for (ChShaftsTorque* link : {static_cast<ChShaftsTorque*>(spring.get()),static_cast<ChShaftsTorque*>(torque.get())})
            std::cout << ',' << link->GetRelativePos() << ',' << link->GetRelativePosDt()
                      << ',' << link->GetRelativePosDt2() << ',' << link->GetReaction1()
                      << ',' << link->GetReaction2();
        std::cout << '\n';
    }
}

int main() {
    std::cout << std::setprecision(17);
    run(0);
    run(1);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" "$tmp/torque.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/torque"
"$tmp/torque" > "$out/cpp.csv"
