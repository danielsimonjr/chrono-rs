#!/usr/bin/env bash
# Usage: bash motor-rotation-torque.sh BUILD OUT
# GetMotorTorque of ChLinkMotorRotationSpeed in the two scenes of motor-rotation-speed.sh (same bodies, frame, solver,
# steps and speed schedule). Headerless cpp.csv, one row per step: scene, step, GetMotorTorque, then GetReaction2
# force[3] and torque[3] (react_force and react_torque, in the axes of frame 2).
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/motor-rotation-torque.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/functions/ChFunctionConst.h"
#include "chrono/physics/ChLinkMotorRotationSpeed.h"
#include "chrono/physics/ChSystemNSC.h"
#include <iomanip>
#include <iostream>

using namespace chrono;

void run(int scene, bool free_stator, double offset) {
    constexpr double dt = 5e-3;
    ChSystemNSC sys;
    sys.SetGravitationalAcceleration({0, 0, -9.81});
    sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
    sys.SetSolverType(ChSolver::Type::PSOR);
    sys.GetSolver()->AsIterative()->SetMaxIterations(2000);
    sys.GetSolver()->AsIterative()->SetTolerance(0);
    auto stator = chrono_types::make_shared<ChBody>();
    stator->SetFixed(!free_stator);
    stator->SetMass(3);
    stator->SetInertiaXX({0.6, 0.5, 0.4});
    auto rotor = chrono_types::make_shared<ChBody>();
    rotor->SetMass(2);
    rotor->SetInertiaXX({0.3, 0.4, 0.5});
    rotor->SetPos({0.5, 0, 0});
    sys.AddBody(stator);
    sys.AddBody(rotor);
    if (free_stator) {
        stator->SetAngVelParent({0.2, -0.1, 0.3});
        rotor->SetAngVelParent({0.2, -0.1, 0.3});
    }
    auto speed = chrono_types::make_shared<ChFunctionConst>(2.0);
    auto motor = chrono_types::make_shared<ChLinkMotorRotationSpeed>();
    motor->Initialize(rotor, stator, ChFramed(ChVector3d(0.5, 0, 0), QuatFromAngleX(0.7)));
    motor->SetSpeedFunction(speed);
    motor->SetAngleOffset(offset);
    sys.AddLink(motor);
    auto vec = [](ChVector3d v) { std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z(); };
    for (int step = 1; step <= 60; ++step) {
        speed->SetConstant(step <= 20 ? 2.0 : step <= 30 ? 0.0 : -1.5);
        sys.DoStepDynamics(dt);
        std::cout << scene << ',' << step << ',' << motor->GetMotorTorque();
        auto w = motor->GetReaction2();
        vec(w.force);
        vec(w.torque);
        std::cout << '\n';
    }
}

int main() {
    std::cout << std::setprecision(17);
    run(0, false, 0.3);
    run(1, true, -0.2);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/cpp.csv"
