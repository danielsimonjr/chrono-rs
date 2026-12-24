#!/usr/bin/env bash
# Usage: bash parser-opensim.sh BUILD OUT
# Columns: case, step, body, time, body/joint/load counts, gravity XYZ,
# fixed, Chrono solver mass, moments XYZ, COM and reference poses (XYZ WXYZ),
# world linear and angular velocities, parent body, joint type, joint pose.
# Type 0 Pin, 1 Ball, 2 Universal, 3 Weld. The base has -1,-1 and identity.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/parser-opensim.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
# Run the three assemblies in separate processes. The C++ parser keeps
# process-global maps containing raw body pointers.
here=$(cd "$(dirname "$0")" && pwd)
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono_parsers/ChParserOpenSim.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/physics/ChLink.h"
#include "chrono/solver/ChIterativeSolver.h"
#include <algorithm>
#include <array>
#include <fstream>
#include <iomanip>
#include <stdexcept>

using namespace chrono;
using chrono::parsers::ChParserOpenSim;

void vector(std::ostream& out, const ChVector3d& v) {
    out << ',' << v.x() << ',' << v.y() << ',' << v.z();
}
void pose(std::ostream& out, const ChFramed& f) {
    vector(out, f.GetPos());
    const auto& q = f.GetRot();
    out << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
}

int main(int argc, char** argv) {
    if (argc != 4) return 1;
    ChSystemSMC system;
    system.SetNumThreads(1);
    system.SetGravityY();
    ChParserOpenSim parser;
    parser.EnableCollision(false);
    parser.SetVisualizationType(ChParserOpenSim::VisType::NONE);
    parser.Parse(system, argv[2]);
    const auto& report = parser.GetReport();
    const auto& bodies = system.GetBodies();
    if (bodies.size() != 3 || report.bodies.size() != 3 ||
        system.GetLinks().size() != 2 || report.joints.size() != 2 || !report.forces.empty())
        throw std::runtime_error("unexpected OpenSim assembly");
    const std::array<std::string, 4> types{"PinJoint", "BallJoint", "UniversalJoint", "WeldJoint"};
    system.GetSolver()->AsIterative()->SetMaxIterations(2048);
    std::ofstream out(argv[3], std::ios::app);
    out << std::setprecision(17);
    for (int step = 0; step <= 16; ++step) {
        if (step > 0 && !system.DoStepDynamics(0.001)) throw std::runtime_error("step failed");
        for (int i = 0; i < 3; ++i) {
            const auto& b = bodies[i];
            const auto j = std::find_if(report.joints.begin(), report.joints.end(), [&](const auto& pair){
                return pair.second.joint->GetBody2() == b.get();
            });
            out << argv[1] << ',' << step << ',' << i << ',' << system.GetChTime()
                << ',' << report.bodies.size() << ',' << report.joints.size() << ',' << report.forces.size();
            vector(out, system.GetGravitationalAcceleration());
            out << ',' << b->IsFixed() << ',' << b->GetMass();
            vector(out, b->GetInertiaXX());
            pose(out, b->GetFrameCOMToAbs());
            pose(out, b->GetFrameRefToAbs());
            vector(out, b->GetPosDt());
            vector(out, b->GetAngVelParent());
            if (j == report.joints.end()) {
                if (!b->IsFixed()) throw std::runtime_error("missing joint");
                out << ",-1,-1";
                pose(out, ChFramed());
            } else {
                if (j->second.standin) throw std::runtime_error("unexpected fallback");
                const auto& link = j->second.joint;
                auto p = std::find_if(bodies.begin(), bodies.end(), [&](auto& a){ return a.get()==link->GetBody1(); });
                auto k = std::find(types.begin(), types.end(), j->second.type);
                if (k == types.end() || p == bodies.end()) throw std::runtime_error("invalid joint");
                out << ',' << (p-bodies.begin()) << ',' << (k-types.begin());
                pose(out,link->GetFrame1Abs());
            }
            out << '\n';
        }
    }
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -DCH_API_COMPILE_PARSERS \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    "$root/src/chrono_parsers/ChParserOpenSim.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
: > "$out/cpp.csv"
"$tmp/reference" 0 "$root/data/opensim/double_pendulum.osim" "$out/cpp.csv"
"$tmp/reference" 1 "$root/data/opensim/spherical_revolute.osim" "$out/cpp.csv"
"$tmp/reference" 2 "$here/../../../rust/tests/parser-opensim.osim" "$out/cpp.csv"
awk -F, 'NF != 44 || tolower($0) ~ /nan|inf/ {exit 1} END {if (NR != 153) exit 1}' "$out/cpp.csv"
