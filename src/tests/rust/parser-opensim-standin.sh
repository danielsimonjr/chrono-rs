#!/usr/bin/env bash
# Usage: bash parser-opensim-standin.sh BUILD OUT
# ChParserOpenSim on decks with CustomJoint and unknown joint types, which the
# parser replaces with spherical stand-ins (Report::JointInfo::standin), and on
# the actuator demo decks with their PrescribedController records, which the
# parser does not read. BUILD is a shared Chrono_core build.
# The cases 5 to 8 are the decks of data/opensim with records that the parser
# skips (constraints, muscles, coordinate limit forces, other model sets),
# products of inertia, repeated joint names and an unknown joint type.
# Headerless parser-opensim-standin.csv, first column the case (0 triple_revolute,
# 1 test, 2 point-actuator, 3 torque-actuator, 4 parser-opensim-standin,
# 5 Rajagopal2015, 6 ScapulothorachicJoint_Shoulder, 7 dancing_dude,
# 8 newton_cradle):
#   body: index, name, x, y, z, e0, e1, e2, e3 of GetFrameRefToAbs
#   mass: index, fixed (0/1), GetMass, GetInertiaXX x y z, GetInertiaXY x y z,
#         position of GetFrameCOMToRef
#   joint: index, name, JointInfo type, standin (0/1), link kind (0 revolute,
#          1 spherical, 2 universal, 3 lock), x, y, z, e0, e1, e2, e3 of
#          GetFrame2Abs (the joint frame on the parent body)
#   force: index, name, ForceInfo type
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/parser-opensim-standin.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
here=$(cd "$(dirname "$0")" && pwd)
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono_parsers/ChParserOpenSim.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/physics/ChLinkLock.h"
#include "chrono/physics/ChLinkUniversal.h"
#include "chrono/physics/ChBodyAuxRef.h"
#include <cstdio>
#include <iostream>
#include <sstream>
using namespace chrono;
using chrono::parsers::ChParserOpenSim;
static void pose(const ChFramed& f) {
    std::printf(",%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g", f.GetPos().x(), f.GetPos().y(), f.GetPos().z(), f.GetRot().e0(),
                f.GetRot().e1(), f.GetRot().e2(), f.GetRot().e3());
}
int main(int argc, char** argv) {
    if (argc != 3)
        return 1;
    ChSystemSMC system;
    ChParserOpenSim parser;
    parser.SetVisualizationType(ChParserOpenSim::VisType::NONE);
    // The parser prints the force set; keep standard output for the rows.
    std::stringstream sink;
    auto* old = std::cout.rdbuf(sink.rdbuf());
    parser.Parse(system, argv[2]);
    std::cout.rdbuf(old);
    const auto& report = parser.GetReport();
    int k = 0;
    for (auto& b : system.GetBodies()) {
        std::printf("%s,body,%d,%s", argv[1], k++, b->GetName().c_str());
        pose(b->GetFrameRefToAbs());
        std::printf("\n");
    }
    k = 0;
    for (auto& b : system.GetBodies()) {
        auto body = std::dynamic_pointer_cast<ChBodyAuxRef>(b);
        auto xx = body->GetInertiaXX();
        auto xy = body->GetInertiaXY();
        auto com = body->GetFrameCOMToRef().GetPos();
        std::printf("%s,mass,%d,%d,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g\n", argv[1], k++,
                    body->IsFixed() ? 1 : 0, body->GetMass(), xx.x(), xx.y(), xx.z(), xy.x(), xy.y(), xy.z(), com.x(),
                    com.y(), com.z());
    }
    k = 0;
    for (auto& link : system.GetLinks()) {
        const auto& info = report.joints.at(link->GetName());
        int kind = std::dynamic_pointer_cast<ChLinkLockRevolute>(link)    ? 0
                   : std::dynamic_pointer_cast<ChLinkLockSpherical>(link) ? 1
                   : std::dynamic_pointer_cast<ChLinkUniversal>(link)     ? 2
                   : std::dynamic_pointer_cast<ChLinkLockLock>(link)      ? 3
                                                                          : -1;
        std::printf("%s,joint,%d,%s,%s,%d,%d", argv[1], k++, link->GetName().c_str(), info.type.c_str(), info.standin ? 1 : 0, kind);
        pose(link->GetFrame2Abs());
        std::printf("\n");
    }
    k = 0;
    for (auto& f : report.forces)
        std::printf("%s,force,%d,%s,%s\n", argv[1], k++, f.first.c_str(), f.second.type.c_str());
    return 0;
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -DCH_API_COMPILE_PARSERS \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    "$root/src/chrono_parsers/ChParserOpenSim.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
: > "$out/parser-opensim-standin.csv"
case=0
for deck in "$root/data/opensim/triple_revolute.osim" "$root/data/opensim/test.osim" "$root/data/opensim/point-actuator.osim" \
    "$root/data/opensim/torque-actuator.osim" "$here/../../../rust/tests/parser-opensim-standin.osim" \
    "$root/data/opensim/Rajagopal2015.osim" "$root/data/opensim/ScapulothorachicJoint_Shoulder.osim" \
    "$root/data/opensim/dancing_dude.osim" "$root/data/opensim/newton_cradle.osim"; do
    "$tmp/reference" "$case" "$deck" >> "$out/parser-opensim-standin.csv"
    case=$((case + 1))
done
