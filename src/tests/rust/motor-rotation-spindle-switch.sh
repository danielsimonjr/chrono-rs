#!/usr/bin/env bash
# Usage: bash motor-rotation-spindle-switch.sh BUILD OUT
# The motor of motor-rotation-spindle.sh (rotor, frame, gravity, initial motion, solver and step), whose spindle changes
# through SetSpindleConstraint every 30 steps: REVOLUTE, FREE, CYLINDRICAL, OLDHAM, REVOLUTE. ChSystem::Update follows
# each change. Without it the next step ends in a segmentation fault: ChLinkMateGeneric::SetupLinkMask
# (ChLinkMate.cpp:78-100) makes constraints without bodies and does not declare the system out of date.
# Headerless cpp.csv, one row per step: spindle (enumeration value), step, time, rotor position[3], rotation[wxyz],
# velocity[3], world angular velocity[3], GetMotorAngleDt, GetMotorTorque.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
yaml=${YAML_CPP_INCLUDE_DIR:-$root/src/chrono_thirdparty/yaml-cpp/include}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/motor-rotation-spindle-switch.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/functions/ChFunctionConst.h"
#include "chrono/physics/ChLinkMotorRotationSpeed.h"
#include "chrono/physics/ChSystemNSC.h"
#include <iomanip>
#include <iostream>

using namespace chrono;

int main() {
    std::cout << std::setprecision(17);
    using S = ChLinkMotorRotation::SpindleConstraint;
    const S spindles[5] = {S::REVOLUTE, S::FREE, S::CYLINDRICAL, S::OLDHAM, S::REVOLUTE};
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
    motor->SetSpindleConstraint(spindles[0]);
    motor->SetSpeedFunction(chrono_types::make_shared<ChFunctionConst>(2.0));
    motor->Initialize(rotor, stator, ChFramed({0.2, 0, 0}, QuatFromAngleAxis(0.4, ChVector3d(1, 1, 0).GetNormalized())));
    sys.AddLink(motor);
    rotor->SetAngVelParent({0.5, -1, 0.3});
    rotor->SetPosDt({0.2, 0, 0.1});
    auto vec = [](ChVector3d v) { std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z(); };
    for (int k = 1; k <= 150; ++k) {
        const S spindle = spindles[(k - 1) / 30];
        if (k > 1 && k % 30 == 1) {
            motor->SetSpindleConstraint(spindle);
            sys.Update(sys.GetChTime(), UpdateFlags::UPDATE_ALL);
        }
        if (!sys.DoStepDynamics(1e-3))
            throw std::runtime_error("integration failed");
        const ChQuaterniond q = rotor->GetRot();
        std::cout << static_cast<int>(spindle) << ',' << k << ',' << sys.GetChTime();
        vec(rotor->GetPos());
        std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
        vec(rotor->GetPosDt());
        vec(rotor->GetAngVelParent());
        std::cout << ',' << motor->GetMotorAngleDt() << ',' << motor->GetMotorTorque() << '\n';
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$yaml" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/cpp.csv"
