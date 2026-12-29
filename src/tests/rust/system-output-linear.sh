#!/usr/bin/env bash
# Usage: bash system-output-linear.sh BUILD OUT
# C++ ChSystem::WriteOutput ASCII frame, step, displacement (m),
# speed (m/s) and force (N) for a free linear motor. Both anchors
# initially coincide 1.5 m from the base along the motor axis.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/system-output-linear.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/functions/ChFunctionConst.h"
#include "chrono/physics/ChLinkMotorLinearSpeed.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/input_output/ChOutputASCII.h"
#include <iomanip>
#include <sstream>
#include <iostream>

using namespace chrono;

int main() {
    ChSystemNSC sys;
    sys.SetGravitationalAcceleration(VNULL);
    sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
    sys.SetSolverType(ChSolver::Type::PSOR);
    sys.GetSolver()->AsIterative()->SetMaxIterations(30);
    sys.GetSolver()->AsIterative()->SetTolerance(0);
    auto base = chrono_types::make_shared<ChBody>();
    auto slider = chrono_types::make_shared<ChBody>();
    base->SetFixed(true);
    slider->SetPos({0, 0, 2});
    slider->SetMass(1);
    sys.AddBody(base);
    sys.AddBody(slider);
    auto speed = chrono_types::make_shared<ChFunctionConst>(2.);
    auto motor = chrono_types::make_shared<ChLinkMotorLinearSpeed>();
    motor->Initialize(slider, base, ChFramed({0, 0, 1.5}, QUNIT));
    motor->SetSpeedFunction(speed);
    motor->SetGuideConstraint(ChLinkMotorLinear::GuideConstraint::FREE);
    motor->SetAvoidPositionDrift(false);
    sys.AddLink(motor);
    std::cout << std::setprecision(17);
    for (int i = 0; i <= 8; ++i) {
        if (i == 4)
            speed->SetConstant(-1.);
        if (i > 0)
            sys.DoStepDynamics(0.125);
        std::stringstream text;
        text << std::setprecision(17);
        ChOutputASCII db(text, ChOutput::Mode::FRAMES);
        sys.WriteOutput(i, db);
        std::string label;
        double position, rate, force;
        while (text >> label && label != "POS/VEL:") {
        }
        if (!(text >> position >> rate >> label >> force) || label != "FORCE:")
            return 1;
        std::cout << i << ',' << position << ',' << rate << ',' << force << '\n';
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/cpp.csv"
