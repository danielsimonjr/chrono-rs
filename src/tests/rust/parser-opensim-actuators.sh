#!/usr/bin/env bash
# Usage: bash parser-opensim-actuators.sh BUILD OUT
# Use Chrono_core plus the in-tree OpenSim parser on rust/tests/parser-opensim-actuators.osim:
# point actuators with a local and a global force and point, torque actuators with a local
# and a global axis. Case 0 sets excitations (push: ramp 0.5 + 20 t, pull: 0.75, twist:
# ramp -1 + 40 t; spin keeps the zero modulation of inactive actuators) and takes 32 steps
# of 0.002 s; case 1 activates all actuators at unit modulation and takes 16 steps; case 2 does
# the same with the torque actuators between the two moving bodies (twist: lever on weight, spin:
# weight on lever), so each torque has a reaction on a body that is not the ground.
# Fields: case, step, body index, time, COM position XYZ and rotation WXYZ, world velocity
# and angular velocity.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
yaml=${YAML_CPP_INCLUDE_DIR:-$root/src/chrono_thirdparty/yaml-cpp/include}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/parser-opensim-actuators.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
here=$(cd "$(dirname "$0")" && pwd)
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono_parsers/ChParserOpenSim.h"
#include "chrono/functions/ChFunctionConst.h"
#include "chrono/functions/ChFunctionRamp.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/solver/ChIterativeSolver.h"
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>
using namespace chrono;
using chrono::parsers::ChParserOpenSim;
void vector(const ChVector3d& v) { std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z(); }
int main(int argc, char** argv) {
    if (argc != 3) return 1;
    const int which = std::stoi(argv[1]);
    ChSystemSMC system;
    system.SetNumThreads(1);
    system.SetGravityY();
    ChParserOpenSim parser;
    parser.EnableCollision(false);
    parser.SetVisualizationType(ChParserOpenSim::VisType::NONE);
    parser.ActivateActuators(which != 0);
    parser.Parse(system, argv[2]);
    if (parser.GetReport().forces.size() != 4 || system.GetBodies().size() != 3)
        throw std::runtime_error("unexpected OpenSim assembly");
    if (which == 0) {
        parser.SetExcitationFunction("push", chrono_types::make_shared<ChFunctionRamp>(0.5, 20));
        parser.SetExcitationFunction("pull", chrono_types::make_shared<ChFunctionConst>(0.75));
        parser.SetExcitationFunction("twist", chrono_types::make_shared<ChFunctionRamp>(-1, 40));
    }
    system.GetSolver()->AsIterative()->SetMaxIterations(2048);
    std::cout << std::setprecision(17);
    const int steps = which == 0 ? 32 : 16;
    for (int step = 0; step <= steps; ++step) {
        if (step > 0 && !system.DoStepDynamics(0.002)) throw std::runtime_error("step failed");
        for (int i = 0; i < 3; ++i) {
            const auto& b = system.GetBodies()[i];
            std::cout << which << ',' << step << ',' << i << ',' << system.GetChTime();
            vector(b->GetPos());
            const auto& q = b->GetRot();
            std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
            vector(b->GetPosDt());
            vector(b->GetAngVelParent());
            std::cout << '\n';
        }
    }
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -DCH_API_COMPILE_PARSERS \
    -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" -isystem "$yaml" "$tmp/reference.cpp" \
    "$root/src/chrono_parsers/ChParserOpenSim.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
deck="$here/../../../rust/tests/parser-opensim-actuators.osim"
# Case 2: the bodyB of twist and spin become the other moving body.
sed -e '/<TorqueActuator name="twist">/,/<\/TorqueActuator>/s|<bodyB>ground</bodyB>|<bodyB>weight</bodyB>|' \
    -e '/<TorqueActuator name="spin">/,/<\/TorqueActuator>/s|<bodyB>ground</bodyB>|<bodyB>lever</bodyB>|' "$deck" > "$tmp/moving.osim"
cmp -s "$deck" "$tmp/moving.osim" && exit 1
{ "$tmp/reference" 0 "$deck"; "$tmp/reference" 1 "$deck"; "$tmp/reference" 2 "$tmp/moving.osim"; } | grep -E "^[012],[0-9]+,[0-2]," > "$out/cpp.csv"
# The parser prints its progress on the standard output; keep the data rows.
awk -F, 'NF != 17 || tolower($0) ~ /nan|inf/ {exit 1} END {if (NR != 201) exit 1}' "$out/cpp.csv"
