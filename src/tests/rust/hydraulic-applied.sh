#!/usr/bin/env bash
# bash hydraulic-applied.sh BUILD OUT [--implicit]
# Read applied residuals on two rotating bodies connected by an actuator.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/hydraulic-applied.XXXXXXXX")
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

void run(bool throttle, bool implicit) {
    constexpr double dt = 1./32768;
    ChSystemSMC sys;
    sys.SetGravitationalAcceleration({0,0,-2});
    sys.SetSolver(std::make_shared<ChSolverSparseQR>());
    std::shared_ptr<ChTimestepperEulerImplicit> solver;
    if (implicit) {
        sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT);
        solver = std::static_pointer_cast<ChTimestepperEulerImplicit>(sys.GetTimestepper());
        solver->SetMaxIters(50);
        solver->SetAbsTolerances(1e-8,1e-8);
        solver->AcceptTerminatedStep(false);
    } else {
        sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
    }
    auto a = std::make_shared<ChBody>();
    auto b = std::make_shared<ChBody>();
    a->SetMass(500);
    b->SetMass(400);
    b->SetPos({.5,.25,0});
    a->SetPosDt({-.01,.0625,.125});
    b->SetPosDt({.01,-.0625,-.125});
    a->SetAngVelParent({-.125,.0625,.03125});
    b->SetAngVelParent({.125,-.03125,-.0625});
    for (auto body : {a,b}) {
        body->SetInertiaXX({12,15,20});
        sys.AddBody(body);
    }
    auto input = std::make_shared<ChFunctionConst>(0.);
    std::shared_ptr<ChHydraulicActuatorBase> actuator;
    if (throttle)
        actuator = std::make_shared<ChHydraulicActuator3>();
    else
        actuator = std::make_shared<ChHydraulicActuator2>();
    const ChVector3d localA(.125,.25,.0625), localB(-.125,0,.0625);
    actuator->SetInputFunction(input);
    // Seed the length and zero speed used by the first external ODE
    // evaluation. Attached points set the actual speed on that Update.
    actuator->SetActuatorInitialLength(.25);
    actuator->Initialize(a, b, true, localA, localB);
    sys.Add(actuator);
    for (int step=1;step<=24;++step) {
        double command = step<=8 ? .625 : step<=20 ? -1 : .375;
        input->SetConstant(command);
        if (!sys.DoStepDynamics(dt))
            throw std::runtime_error("failed actuator step");
        ChVector3d delta = actuator->GetPoint2Abs()-actuator->GetPoint1Abs();
        ChVector3d normal = delta.GetNormalized();
        double speed = Vdot(normal,b->PointSpeedLocalToParent(localB)-a->PointSpeedLocalToParent(localA));
        auto pressure = actuator->GetCylinderPressures();
        ChVector3d piston = normal * actuator->GetActuatorForce();
        for (auto body : {a, b}) {
            ChVector3d f = body == a ? -piston : piston;
            ChVector3d local = body == a ? localA : localB;
            ChVector3d total = f + body->GetMass() * sys.GetGravitationalAcceleration();
            auto spin = body->GetAngVelLocal();
            ChVector3d torque = Vcross(local, body->TransformDirectionParentToLocal(f)) -
                                Vcross(spin, body->GetInertia() * spin);
            if ((total-body->GetAppliedForce()).Length() > 1e-9 ||
                (torque-body->GetAppliedTorque()).Length() > 1e-9)
                throw std::runtime_error("applied load does not match scattered state");
        }
        std::cout << throttle << ',' << step << ',' << command << ',' << actuator->GetValvePosition()
                  << ',' << pressure[0] << ',' << pressure[1] << ',' << (throttle ? actuator->GetStates()(3) : 0)
                  << ',' << delta.Length()-.25 << ',' << speed << ',' << actuator->GetActuatorForce();
        for (auto body : {a,b}) {
            xyz(body->GetPos());
            const auto& q = body->GetRot();
            std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
            xyz(body->GetPosDt());
            xyz(body->GetAngVelParent());
            xyz(body->GetAppliedForce());
            xyz(body->GetAppliedTorque());
        }
        if (implicit) std::cout << ',' << solver->GetNumStepIterations();
        std::cout << '\n';
    }
}

int main(int argc, char**) {
    std::cout << std::setprecision(17);
    run(false, argc>1);
    run(true, argc>1);
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$build" -isystem "$eigen" \
    "$tmp/reference.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
case "${3:-}" in
    "") "$tmp/reference" > "$out/cpp.csv" ;;
    --implicit) "$tmp/reference" --implicit > "$out/cpp.csv" ;;
    *) exit 2 ;;
esac
