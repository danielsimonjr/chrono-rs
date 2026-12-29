#!/usr/bin/env bash
# Usage: bash system-output-motor.sh BUILD OUT [--drive]
# C++ ChSystem::WriteOutput, ASCII frames. Columns are step, measured angle
# (rad), measured rate (rad/s) and motor torque (N m). The rotor starts
# aligned despite a 0.35 rad command offset, turns forward then reverses.
# --drive uses a free spindle with angle drift correction off, matching
# Drive::rotation. The rotor starts turned relative to its joint frame.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/system-output-motor.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/functions/ChFunctionConst.h"
#include "chrono/physics/ChLinkMotorRotationSpeed.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/input_output/ChOutputASCII.h"
#include <iomanip>
#include <sstream>
#include <iostream>

using namespace chrono;

int main(int argc, char** argv) {
    const bool drive = argc == 2 && std::string(argv[1]) == "--drive";
    ChSystemNSC sys;
    sys.SetGravitationalAcceleration(VNULL);
    sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
    sys.SetSolverType(ChSolver::Type::PSOR);
    sys.GetSolver()->AsIterative()->SetMaxIterations(30);
    sys.GetSolver()->AsIterative()->SetTolerance(0);
    auto stator = chrono_types::make_shared<ChBody>();
    auto rotor = chrono_types::make_shared<ChBody>();
    stator->SetFixed(true);
    rotor->SetInertiaXX({1, 1, 1});
    if (drive)
        rotor->SetRot(QuatFromAngleZ(0.7));
    sys.AddBody(stator);
    sys.AddBody(rotor);
    auto speed = chrono_types::make_shared<ChFunctionConst>(20.);
    auto motor = chrono_types::make_shared<ChLinkMotorRotationSpeed>();
    motor->Initialize(rotor, stator, ChFramed(VNULL, QUNIT));
    motor->SetSpeedFunction(speed);
    if (drive) {
        motor->SetSpindleConstraint(ChLinkMotorRotation::SpindleConstraint::FREE);
        motor->AvoidAngleDrift(false);
    } else {
        motor->SetAngleOffset(0.35);
    }
    sys.AddLink(motor);
    std::cout << std::setprecision(17);
    for (int i = 0; i <= 140; ++i) {
        if (i == 49)
            speed->SetConstant(-20.);
        if (i > 0)
            sys.DoStepDynamics(0.01);
        std::stringstream text;
        text << std::setprecision(17);
        ChOutputASCII db(text, ChOutput::Mode::FRAMES);
        sys.WriteOutput(i, db);
        std::string label;
        double angle, rate, torque;
        while (text >> label && label != "ANG/VEL:") {
        }
        if (!(text >> angle >> rate >> label >> torque) || label != "TORQUE:")
            return 1;
        std::cout << i << ',' << angle << ',' << rate << ',' << torque << '\n';
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" "${@:3}" > "$out/cpp.csv"
