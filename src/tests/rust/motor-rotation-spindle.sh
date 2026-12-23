#!/usr/bin/env bash
# Usage: bash motor-rotation-spindle.sh BUILD OUT
# ChLinkMotorRotationSpeed (AvoidAngleDrift on, constant speed 2 rad/s) between a rotor (body 1: mass 2, inertia
# 0.1, 0.2, 0.3, at (0.3, 0.1, -0.2)) and a fixed stator (body 2), initialized at the frame (0.2, 0, 0) turned by
# 0.4 rad about (1, 1, 0)/sqrt(2), with each spindle constraint: scene 0 REVOLUTE, 1 FREE, 2 CYLINDRICAL, 3 OLDHAM
# (ChLinkMotorRotation.cpp:41-73). Gravity (0, -9.81, -3); the rotor starts with angular velocity (0.5, -1, 0.3) and
# velocity (0.2, 0, 0.1) so that every free freedom moves. Linearized implicit Euler, PSOR with 2000 sweeps and
# tolerance zero, 120 steps of 1 ms.
# Headerless cpp.csv, one row per step: scene, step, time, rotor position[3], rotation[wxyz], velocity[3], world
# angular velocity[3], GetMotorAngleDt, GetMotorTorque.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/motor-rotation-spindle.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/functions/ChFunctionConst.h"
#include "chrono/physics/ChLinkMotorRotationSpeed.h"
#include "chrono/physics/ChSystemNSC.h"
#include <iomanip>
#include <iostream>

using namespace chrono;

void run(int scene) {
    using S = ChLinkMotorRotation::SpindleConstraint;
    const S spindles[4] = {S::REVOLUTE, S::FREE, S::CYLINDRICAL, S::OLDHAM};
    ChSystemNSC sys;
    sys.SetGravitationalAcceleration(ChVector3d(0, -9.81, -3));
    sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
    sys.SetSolverType(ChSolver::Type::PSOR);
    sys.GetSolver()->AsIterative()->SetMaxIterations(2000);
    sys.GetSolver()->AsIterative()->SetTolerance(0);
    auto rotor = chrono_types::make_shared<ChBody>();
    rotor->SetMass(2);
    rotor->SetInertiaXX({0.1, 0.2, 0.3});
    rotor->SetPos({0.3, 0.1, -0.2});
    sys.AddBody(rotor);
    auto stator = chrono_types::make_shared<ChBody>();
    stator->SetFixed(true);
    sys.AddBody(stator);
    auto motor = chrono_types::make_shared<ChLinkMotorRotationSpeed>();
    motor->SetSpindleConstraint(spindles[scene]);
    motor->SetSpeedFunction(chrono_types::make_shared<ChFunctionConst>(2.0));
    motor->Initialize(rotor, stator, ChFramed({0.2, 0, 0}, QuatFromAngleAxis(0.4, ChVector3d(1, 1, 0).GetNormalized())));
    sys.AddLink(motor);
    rotor->SetAngVelParent({0.5, -1, 0.3});
    rotor->SetPosDt({0.2, 0, 0.1});
    auto vec = [](ChVector3d v) { std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z(); };
    for (int k = 1; k <= 120; ++k) {
        if (!sys.DoStepDynamics(1e-3))
            throw std::runtime_error("integration failed");
        const ChQuaterniond q = rotor->GetRot();
        std::cout << scene << ',' << k << ',' << sys.GetChTime();
        vec(rotor->GetPos());
        std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
        vec(rotor->GetPosDt());
        vec(rotor->GetAngVelParent());
        std::cout << ',' << motor->GetMotorAngleDt() << ',' << motor->GetMotorTorque() << '\n';
    }
}

int main() {
    std::cout << std::setprecision(17);
    for (int i = 0; i < 4; i++)
        run(i);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/cpp.csv"
