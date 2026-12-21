#!/usr/bin/env bash
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
# bash shaft-coupled-sweep.sh BUILD OUT. Headerless cpp.csv.
# solver (0 PSOR / 1 Jacobi), angled, step, dt, ratio, modulation,
# three loads, three (angle, rate) pairs, rigid position, velocity,
# quaternion wxyz, world spin, clutch reaction on A, gearbox A/B and
# housing reaction, rotation then translation reaction on shaft and body.
# Finish with iterations, maximum violation, maximum multiplier change.
# All truss reaction vectors are in truss coordinates.
tmp=$(mktemp -d)
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/body.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
#include "chrono/physics/ChShaftBodyConstraint.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChShaft.h"

#include <type_traits>
#include "chrono/physics/ChShaftsClutch.h"
#include "chrono/physics/ChShaftsGearbox.h"
#include "chrono/physics/ChShaftsGearboxAngled.h"
#include "chrono/solver/ChSolverPJacobi.h"
#include "chrono/solver/ChSolverPSOR.h"

using namespace chrono;

void xyz(ChVector3d v) {
    std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
}

template<class Gearbox>
void run(bool jacobi) {
    constexpr bool angled = std::is_same_v<Gearbox, ChShaftsGearboxAngled>;
    ChSystemNSC sys;
    sys.SetNumThreads(1);
    std::shared_ptr<ChIterativeSolverVI> solver;
    if (jacobi) solver = std::make_shared<ChSolverPJacobi>();
    else solver = std::make_shared<ChSolverPSOR>();
    solver->SetMaxIterations(6);
    solver->SetOmega(jacobi ? .25 : .75);
    solver->SetTolerance(0);
    solver->SetSharpnessLambda(.875);
    solver->EnableWarmStart(true);
    solver->SetRecordViolation(true);
    sys.SetSolver(solver);
    sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
    sys.SetGravitationalAcceleration({0,0,-1});
    auto a = std::make_shared<ChShaft>();
    auto b = std::make_shared<ChShaft>();
    a->SetInertia(2.);
    b->SetInertia(.5);
    a->SetPos(8.);
    b->SetPos(-4.);
    a->SetPosDt(.25);
    b->SetPosDt(-.125);
    sys.AddShaft(a);
    sys.AddShaft(b);
    auto c = std::make_shared<ChShaft>();
    c->SetInertia(.75);
    sys.AddShaft(c);
    auto truss = std::make_shared<ChBody>();
    truss->SetMass(3);
    truss->SetInertiaXX({2,3,4});
    truss->SetRot({.8,0,.6,0});
    truss->SetPos({1,-.5,2});
    truss->SetPosDt({.5,.25,-.5});
    truss->SetAngVelParent({.25,-.125,.5});
    sys.AddBody(truss);
    auto slot = truss->AddAccumulator();
    truss->AccumulateTorque(slot, {.5,-.25,1}, true);
    auto lock = std::make_shared<ChShaftsClutch>();
    lock->Initialize(a,b);
    lock->SetTorqueLimit(2.5);
    sys.Add(lock);
    auto gear = std::make_shared<Gearbox>();
    ChVector3d input=VECT_Z, output=VECT_X;
    if constexpr (angled)
        gear->Initialize(a,b,truss,input,output);
    else
        gear->Initialize(a,b,truss,input);
    sys.Add(gear);
    auto rot = std::make_shared<ChShaftBodyRotation>();
    auto slide = std::make_shared<ChShaftBodyTranslation>();
    if (!rot->Initialize(b,truss,VECT_X) || !slide->Initialize(c,truss,-VECT_Y,{0,.25,.5}))
        throw std::runtime_error("invalid coupling");
    sys.Add(rot);
    sys.Add(slide);
    for (int n=1; n<=32; ++n) {
        const double ratio = n<=16 ? -.75 : 1.25;
        const double modulation = n<=8 ? .25 : n<=24 ? 1. : 0.;
        const double dt = n<=24 ? 1./128 : 1./256;
        solver->SetTolerance(n<=24 ? 0 : .005);
        gear->SetTransmissionRatio(ratio);
        lock->SetModulation(modulation);
        a->SetAppliedLoad(n<=20 ? 4 : -2);
        b->SetAppliedLoad(n<=20 ? -1 : 3);
        c->SetAppliedLoad(n<=16 ? 1 : -3);
        sys.ForceUpdate();
        if (!sys.DoStepDynamics(dt)) throw std::runtime_error("solve failed");
        auto q = truss->GetRot();
        std::cout << jacobi << ',' << angled << ',' << n << ',' << dt << ',' << ratio << ',' << modulation;
        for (auto s : {a,b,c}) std::cout << ',' << s->GetAppliedLoad();
        for (auto s : {a,b,c}) std::cout << ',' << s->GetPos() << ',' << s->GetPosDt();
        xyz(truss->GetPos());
        xyz(truss->GetPosDt());
        std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
        xyz(truss->GetAngVelParent());
        std::cout << ',' << lock->GetReaction1() << ',' << gear->GetReaction1() << ',' << gear->GetReaction2();
        xyz(gear->GetTorqueReactionOnBody());
        std::cout << ',' << rot->GetTorqueReactionOnShaft();
        xyz(rot->GetTorqueReactionOnBody());
        std::cout << ',' << slide->GetForceReactionOnShaft();
        xyz(slide->GetForceReactionOnBody());
        std::cout << ',' << solver->GetIterations() << ',' << solver->GetError()
                  << ',' << solver->GetDeltalambdaHistory().at(solver->GetIterations()-1) << '\n';
    }
}

int main() {
    std::cout << std::setprecision(17);
    for (bool jacobi : {false,true}) {
        run<ChShaftsGearbox>(jacobi);
        run<ChShaftsGearboxAngled>(jacobi);
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" "$tmp/body.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/body"
"$tmp/body" > "$out/cpp.csv"
