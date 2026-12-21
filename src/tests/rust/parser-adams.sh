#!/usr/bin/env bash
# Usage: bash parser-adams.sh BUILD OUT
# Use Chrono_core plus the in-tree Adams parser and generated tokenizer.
# Run each model in its own process because ChParserAdams caches file-global maps.
# Fields: case, body and joint counts, gravity XYZ, joint id, kind (0 revolute,
# 1 prismatic, 2 cylindrical, 3 spherical, 4 universal), I and J part IDs,
# both absolute joint frames (XYZ WXYZ), both axes XYZ (X/Y for universal,
# Z otherwise), part id, fixed, mass, diagonal inertia, COM and reference frames,
# then world velocity and angular velocity after one 0.005 s step.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/parser-adams.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono_parsers/ChParserAdams.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/physics/ChLink.h"
#include "chrono/solver/ChIterativeSolver.h"

#include <array>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>

using namespace chrono;
using chrono::parsers::ChParserAdams;

void vector(std::ostream& out, const ChVector3d& v) {
    out << ',' << v.x() << ',' << v.y() << ',' << v.z();
}
void pose(std::ostream& out, const ChFramed& f) {
    vector(out, f.GetPos());
    const auto& q = f.GetRot();
    out << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
}

int main(int argc, char** argv) {
    if (argc != 3) return 1;
    ChSystemSMC sys;
    sys.SetNumThreads(1);
    sys.SetGravityY();
    ChParserAdams parser;
    parser.SetVisualizationType(ChParserAdams::VisType::NONE);
    parser.Parse(sys, argv[2]);
    const auto& report = parser.GetReport();
    if (report.bodies.size() != 2 || sys.GetBodies().size() != 2 ||
        report.joints.size() != 1 || sys.GetLinks().size() != 1)
        throw std::runtime_error("unexpected Adams assembly");
    const auto& [name, info] = *report.joints.begin();
    const auto& j = info.joint;
    const std::array<std::string, 5> types{"REVOLUTE", "TRANSLATIONAL", "CYLINDRICAL", "SPHERICAL", "HOOKE"};
    size_t k = 0;
    while (types.at(k) != info.type) ++k;
    auto a = j->GetFrame1Abs();
    auto b = j->GetFrame2Abs();
    std::array<std::ostringstream, 2> rows;
    for (int i = 0; i < 2; ++i) {
        auto& out = rows[i];
        const auto& part = sys.GetBodies()[i];
        out << std::setprecision(17) << argv[1] << ',' << report.bodies.size() << ',' << report.joints.size();
        vector(out, sys.GetGravitationalAcceleration());
        out << ',' << std::stoi(name) << ',' << k << ','
            << std::stoi(dynamic_cast<ChBody*>(j->GetBody1())->GetName()) << ','
            << std::stoi(dynamic_cast<ChBody*>(j->GetBody2())->GetName());
        pose(out, a);
        pose(out, b);
        vector(out, a.GetRot().Rotate(k == 4 ? VECT_X : VECT_Z));
        vector(out, b.GetRot().Rotate(k == 4 ? VECT_Y : VECT_Z));
        out << ',' << std::stoi(part->GetName()) << ',' << part->IsFixed() << ',' << part->GetMass();
        vector(out, part->GetInertiaXX());
        pose(out, part->GetFrameCOMToAbs());
        pose(out, part->GetFrameRefToAbs());
    }
    // ChLinkLockPrismatic couples the slider lever arm to rotation. Use
    // converged PSOR rows to compare with the equivalent reduced equations.
    sys.GetSolver()->AsIterative()->SetMaxIterations(2048);
    if (!sys.DoStepDynamics(.005)) throw std::runtime_error("failed first step");
    for (int i = 0; i < 2; ++i) {
        const auto& part = sys.GetBodies()[i];
        vector(rows[i], part->GetPosDt());
        vector(rows[i], part->GetAngVelParent());
        std::cout << rows[i].str() << '\n';
    }
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -DCH_API_COMPILE_PARSERS \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    "$root/src/chrono_parsers/ChParserAdams.cpp" "$root/src/chrono_parsers/ChParserAdamsTokenizer.yy.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
models=({Revolute,Spherical}_Case0{1,2} {Prismatic,Cylindrical,Universal}_Case0{1,2,3})
for id in "${!models[@]}"; do
    "$tmp/reference" "$id" "$root/data/testing/joints/adams_models/test_${models[id]}.adm"
done > "$out/cpp.csv"
awk -F, 'NF != 56 || tolower($0) ~ /nan|inf/ {exit 1} END {if (NR != 26) exit 1}' "$out/cpp.csv"
