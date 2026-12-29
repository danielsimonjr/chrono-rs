#!/usr/bin/env bash
# Usage: bash system-output-shafts.sh BUILD OUT
# C++ ChSystem::WriteOutput, ASCII frames. Columns are step, position,
# speed, acceleration and torque for each shaft, relative position, speed
# and acceleration, then the two gear reactions.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/system-output-shafts.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/physics/ChShaftsGear.h"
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
    auto input = chrono_types::make_shared<ChShaft>();
    auto output = chrono_types::make_shared<ChShaft>();
    input->SetInertia(1);
    output->SetInertia(1);
    input->SetAppliedLoad(5);
    sys.AddShaft(input);
    sys.AddShaft(output);
    auto gear = chrono_types::make_shared<ChShaftsGear>();
    gear->Initialize(input, output);
    gear->SetTransmissionRatio(2);
    gear->AvoidPhaseDrift(false);
    sys.Add(gear);
    std::cout << std::setprecision(17);
    for (int i = 0; i <= 8; ++i) {
        if (i == 4)
            input->SetAppliedLoad(-10);
        if (i > 0)
            sys.DoStepDynamics(0.125);
        std::stringstream text;
        text << std::setprecision(17);
        ChOutputASCII db(text, ChOutput::Mode::FRAMES);
        sys.WriteOutput(i, db);
        std::cout << i;
        for (int k = 0; k < 3; ++k) {
            std::string label;
            double angle, rate, acceleration, torque;
            while (text >> label && label != "POS/VEL/ACC:") {
            }
            if (!(text >> angle >> rate >> acceleration >> label))
                return 1;
            std::cout << ',' << angle << ',' << rate << ',' << acceleration;
            if (k < 2) {
                if (label != "LOAD:" || !(text >> torque))
                    return 1;
                std::cout << ',' << torque;
            } else {
                double second;
                if (label != "REACTION" || !(text >> label >> torque >> second) || label != "1/2:")
                    return 1;
                std::cout << ',' << torque << ',' << second;
            }
        }
        std::cout << '\n';
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/cpp.csv"
