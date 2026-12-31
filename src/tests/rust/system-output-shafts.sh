#!/usr/bin/env bash
# Usage: bash system-output-shafts.sh BUILD OUT [--torsion|--motor|--clutch|--freewheel]
# C++ ChSystem::WriteOutput, ASCII frames. Columns are step, position,
# speed, acceleration and torque for each shaft, relative position, speed
# and acceleration, then both couple reactions.
# The symmetric clutch transmits at most 3 N m. It locks under 5 N m
# and slips under -10 N m. The forward freewheel runs free first and
# engages when the relative motion reverses. Both use PSOR.
# The motor ramps through zero. The command at output time differs from
# the preceding sample used for the shaft accelerations. The motor run
# also repeats the same motion with a constant command updated between
# solves and checks that both methods write identical frames.
# In the spring case, frames 9 and 10 sample a shaft edit before the
# next update. Frame 11 reads the next accepted step. Frames 12 and 13
# cover both shafts forced to rest and the subsequent solve.
set -euo pipefail
case "${3:-}" in
    "") mode=gear ;;
    --motor) mode=motor ;;
    --torsion) mode=torsion ;;
    --clutch) mode=clutch ;;
    --freewheel) mode=freewheel ;;
    *) echo "Unknown output case $3" >&2; exit 2 ;;
esac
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
#include "chrono/functions/ChFunctionConst.h"
#include "chrono/functions/ChFunctionRamp.h"
#include "chrono/physics/ChShaftsClutch.h"
#include "chrono/physics/ChShaftsFreewheel.h"
#include "chrono/physics/ChShaftsGear.h"
#include "chrono/physics/ChShaftsMotorLoad.h"
#include "chrono/physics/ChShaftsTorsionSpring.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/input_output/ChOutputASCII.h"
#include <iomanip>
#include <sstream>
#include <iostream>
#include <string>

using namespace chrono;

int main(int argc, char* argv[]) {
    const bool torsion = argc == 2 && std::string(argv[1]) == "torsion";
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
    std::shared_ptr<ChFunctionConst> command;
    if (argc == 2 && std::string(argv[1]) == "clutch") {
        auto clutch = chrono_types::make_shared<ChShaftsClutch>();
        clutch->Initialize(input, output);
        clutch->SetTorqueLimit(3);
        sys.Add(clutch);
    } else if (argc == 2 && std::string(argv[1]) == "freewheel") {
        auto wheel = chrono_types::make_shared<ChShaftsFreewheel>();
        wheel->Initialize(input, output);
        wheel->SetJammingMode();
        wheel->SetFreeForward();
        sys.Add(wheel);
    } else if (torsion) {
        auto spring = chrono_types::make_shared<ChShaftsTorsionSpring>();
        spring->Initialize(input, output);
        spring->SetTorsionalStiffness(12);
        spring->SetTorsionalDamping(1);
        sys.Add(spring);
    } else if (argc == 2 && (std::string(argv[1]) == "motor" || std::string(argv[1]) == "commands")) {
        auto motor = chrono_types::make_shared<ChShaftsMotorLoad>();
        motor->Initialize(input, output);
        if (std::string(argv[1]) == "commands") {
            command = chrono_types::make_shared<ChFunctionConst>(2.);
            motor->SetLoadFunction(command);
        } else {
            motor->SetLoadFunction(chrono_types::make_shared<ChFunctionRamp>(2., -4.));
        }
        sys.Add(motor);
    } else {
        auto gear = chrono_types::make_shared<ChShaftsGear>();
        gear->Initialize(input, output);
        gear->SetTransmissionRatio(2);
        gear->AvoidPhaseDrift(false);
        sys.Add(gear);
    }
    std::cout << std::setprecision(17);
    for (int i = 0; i <= (torsion ? 13 : 8); ++i) {
        if (i == 4)
            input->SetAppliedLoad(-10);
        if (i == 9) {
            input->SetPos(0.25);
            input->SetPosDt(0.5);
        }
        if (i == 12) {
            input->ForceToRest();
            output->ForceToRest();
        }
        if ((i > 0 && i <= 8) || i == 11 || i == 13)
            sys.DoStepDynamics(0.125);
        if (command)
            command->SetConstant(2. - 0.5 * i);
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
"$tmp/reference" "$mode" > "$out/cpp.csv"
if [[ $mode == motor ]]; then
    "$tmp/reference" commands > "$tmp/commands.csv"
    cmp "$out/cpp.csv" "$tmp/commands.csv"
fi
