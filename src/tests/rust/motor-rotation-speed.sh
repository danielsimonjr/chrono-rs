#!/usr/bin/env bash
# Usage: bash motor-rotation-speed.sh BUILD OUT
# ChLinkMotorRotationSpeed (angle drift avoidance on, the default) between a rotor and a stator on a frame tilted about
# X, with a PSOR solver of 2000 sweeps and tolerance zero, gravity along -Z and steps of 5 ms. The angle offset puts the
# first steps at the recovery clamp (0.6). The speed is 2 rad/s for steps 1-20, zero for steps 21-30 and -1.5 rad/s
# after. Scene 0 has a fixed stator and offset 0.3 rad; scene 1 a free stator with initial spins and offset -0.2 rad.
# Headerless cpp.csv, one row per step: scene, step, time, GetMotorAngleDt, then for the rotor and the stator:
# position[3], rotation[wxyz], velocity[3], world angular velocity[3].
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/motor-rotation-speed.XXXXXXXX")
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
    auto quat = [](ChQuaterniond q) { std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3(); };
    for (int step = 1; step <= 60; ++step) {
        speed->SetConstant(step <= 20 ? 2.0 : step <= 30 ? 0.0 : -1.5);
        sys.DoStepDynamics(dt);
        std::cout << scene << ',' << step << ',' << sys.GetChTime() << ',' << motor->GetMotorAngleDt();
        for (auto& b : {rotor, stator}) {
            vec(b->GetPos());
            quat(b->GetRot());
            vec(b->GetPosDt());
            vec(b->GetAngVelParent());
        }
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
