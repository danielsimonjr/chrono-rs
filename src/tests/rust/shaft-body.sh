#!/usr/bin/env bash
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
# BUILD OUT generates cpp.csv with a rotary and a translational shaft
# attached to the same freely moving truss. Headerless rows contain
# step,time,loads A/B,axes A/B,anchor B,angle and speed A/B,position,
# velocity,quaternion wxyz,world and local spin,shaft then local body
# reactions A/B,projected speeds A/B at end pose and B at incoming pose.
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

using namespace chrono;

void xyz(ChVector3d v) {
    std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
}

int main() {
    std::cout << std::setprecision(17);
    ChSystemNSC sys;
    sys.SetSolverType(ChSolver::Type::SPARSE_QR);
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
    auto rot = std::make_shared<ChShaftBodyRotation>();
    auto slide = std::make_shared<ChShaftBodyTranslation>();
    if (!rot->Initialize(a,truss,{2,0,0}) || !slide->Initialize(b,truss,{0,-3,0},{0,.25,.5}))
        throw std::runtime_error("invalid coupling");
    sys.Add(rot);
    sys.Add(slide);
    for (int n=1; n<=96; ++n) {
        if (n==17) rot->SetShaftDirection({2,3,-6});
        if (n==25) slide->SetShaftDirection({-2,1,2});
        if (n==33) slide->SetShaftPos({-.25,.5,-.75});
        if (n==49) {
            rot->SetShaftDirection({0,0,-4});
            slide->SetShaftDirection({0,0,2});
            slide->SetShaftPos(VNULL);
        }
        if (n==65) slide->SetShaftPos({.75,0,.25});
        if (n==81) rot->SetShaftDirection({1,0,0});
        a->SetAppliedLoad(n<=48 ? 4 : -2);
        b->SetAppliedLoad(n<=48 ? -1 : 3);
        sys.ForceUpdate();
        auto x = rot->GetShaftDirection();
        auto y = slide->GetShaftDirection();
        auto p = slide->GetShaftPos();
        auto y0 = truss->TransformDirectionLocalToParent(y);
        sys.DoStepDynamics(1./128);
        auto w = truss->GetAngVelLocal();
        auto v = truss->GetPosDt();
        auto q = truss->GetRot();
        std::cout << n << ',' << sys.GetChTime() << ',' << a->GetAppliedLoad() << ',' << b->GetAppliedLoad();
        xyz(x);
        xyz(y);
        xyz(p);
        std::cout << ',' << a->GetPos() << ',' << a->GetPosDt() << ',' << b->GetPos() << ',' << b->GetPosDt();
        xyz(truss->GetPos());
        xyz(v);
        std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
        xyz(truss->GetAngVelParent());
        xyz(w);
        std::cout << ',' << rot->GetTorqueReactionOnShaft();
        xyz(rot->GetTorqueReactionOnBody());
        std::cout << ',' << slide->GetForceReactionOnShaft();
        xyz(slide->GetForceReactionOnBody());
        std::cout << ',' << Vdot(x,w) << ',' << Vdot(truss->PointSpeedLocalToParent(p),truss->TransformDirectionLocalToParent(y))
                  << ',' << Vdot(y0,v)+Vdot(w,Vcross(p,y)) << '\n';
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" "$tmp/body.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/body"
"$tmp/body" > "$out/cpp.csv"
