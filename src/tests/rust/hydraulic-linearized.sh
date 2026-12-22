#!/usr/bin/env bash
# bash hydraulic-linearized.sh BUILD OUT
# Two independent circuits share the middle body of a three-body mechanism.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/hydraulic-linearized.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChHydraulicActuator.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/functions/ChFunctionConst.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono/timestepper/ChTimestepperImplicit.h"
#include <cmath>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
using namespace chrono;

void xyz(ChVector3d v) {
    std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
}


int main() {
    std::cout << std::setprecision(17);
    ChSystemSMC sys;
    sys.SetGravitationalAcceleration({0,0,-2});
    sys.SetSolver(std::make_shared<ChSolverSparseQR>());
    sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);

    auto a = std::make_shared<ChBody>();
    auto b = std::make_shared<ChBody>();
    auto c = std::make_shared<ChBody>();
    a->SetMass(500);
    b->SetMass(400);
    c->SetMass(250);
    b->SetPos({.5,.25,0});
    c->SetPos({1,.25,.5});
    a->SetPosDt({-.01,.0625,.125});
    b->SetPosDt({.01,-.0625,-.125});
    c->SetPosDt({.0078125,0,.0625});
    a->SetAngVelParent({-.125,.0625,.03125});
    b->SetAngVelParent({.125,-.03125,-.0625});
    c->SetAngVelParent({0,.25,0});
    for (auto body : {a,b,c}) {
        body->SetInertiaXX({12,15,20});
        sys.AddBody(body);
    }

    auto first = std::make_shared<ChFunctionConst>(0.);
    auto second = std::make_shared<ChFunctionConst>(0.);
    auto piston = std::make_shared<ChHydraulicActuator2>();
    auto throttle = std::make_shared<ChHydraulicActuator3>();
    piston->SetInputFunction(first);
    throttle->SetInputFunction(second);
    piston->SetActuatorInitialLength(.25);
    throttle->SetActuatorInitialLength(.25);
    piston->Initialize(a,b,true,{.125,.25,.0625},{-.125,0,.0625});
    throttle->Initialize(b,c,true,{.125,0,.25},{-.125,0,-.25});
    sys.Add(piston);
    sys.Add(throttle);
    for (int step=1;step<=24;++step) {
        double u = step<=8 ? .625 : step<=20 ? -1 : .375;
        double v = step<=12 ? -.375 : .75;
        first->SetConstant(u);
        second->SetConstant(v);
        if (!sys.DoStepDynamics(1./32768))
            throw std::runtime_error("failed actuator step");
        std::cout << step << ',' << u << ',' << v;
        auto record = [](const auto& m, int n) {
            const auto& y = m->GetStates();
            std::cout << ',' << y(0) << ',' << y(1) << ',' << y(2) << ',' << (n==4 ? y(3) : 0)
                      << ',' << (m->GetPoint2Abs()-m->GetPoint1Abs()).Length()-.25
                      << ',' << m->GetActuatorForce();
        };
        record(piston,3);
        record(throttle,4);
        for (auto body : {a,b,c}) {
            xyz(body->GetPos());
            const auto& q = body->GetRot();
            std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
            xyz(body->GetPosDt());
            xyz(body->GetAngVelParent());
            xyz(body->GetAppliedForce());
            xyz(body->GetAppliedTorque());
        }
        std::cout << '\n';
    }
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$build" -isystem "$eigen" \
    "$tmp/reference.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/cpp.csv"
