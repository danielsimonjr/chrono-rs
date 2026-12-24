#!/usr/bin/env bash
# Usage: bash parser-adams-shapes.sh BUILD OUT
# Use Chrono_core plus the in-tree Adams parser and generated tokenizer on the
# thirteen joint decks of data/testing/joints/adams_models (cases 0-12, LOADED
# visualization) and on rust/tests/parser-adams-shapes.adm, a revolute deck with
# an ellipsoid, a box and a spring drawing (case 13 verbose with LOADED shapes,
# case 14 with VisType::NONE). Each case runs in its own process because
# ChParserAdams caches file-global maps.
# Rows: case, then
#   shape,body,kind,a,b,c,frame XYZ WXYZ   kind 0 cylinder (radius, height, 0),
#                                          1 ellipsoid (semiaxes), 2 box (half lengths)
#   lists,GetBodyList size,GetJointList size
#   getbody,NAME,index of GetBody in the system bodies (-1 for none)
#   getjoint,NAME,index of GetJoint in the system links (-1 for none)
#   report,LINE   PrintReport; the entry lines of each section are sorted, because
#                 the report maps are unordered
#   console,LINE  the console text of Parse (the "Unexpected token" lines of a box
#                 whose corner field is the abbreviation COR)
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/parser-adams-shapes.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
here=$(cd "$(dirname "$0")" && pwd)
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono_parsers/ChParserAdams.h"
#include "chrono/assets/ChVisualShapeBox.h"
#include "chrono/assets/ChVisualShapeCylinder.h"
#include "chrono/assets/ChVisualShapeEllipsoid.h"
#include "chrono/physics/ChSystemNSC.h"
#include <algorithm>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>
using namespace chrono;
using chrono::parsers::ChParserAdams;
int main(int argc, char** argv) {
    if (argc != 4) return 1;
    const std::string which = argv[1], mode = argv[3];
    ChSystemNSC sys;
    ChParserAdams parser;
    if (mode == "verbose") parser.SetVerbose(true);
    if (mode == "none") parser.SetVisualizationType(ChParserAdams::VisType::NONE);
    std::ostringstream console;
    auto* saved = std::cout.rdbuf(console.rdbuf());
    parser.Parse(sys, argv[2]);
    std::ostringstream report;
    std::cout.rdbuf(report.rdbuf());
    parser.PrintReport();
    std::cout.rdbuf(saved);
    std::cout << std::setprecision(17);
    const auto& bodies = sys.GetBodies();
    for (size_t i = 0; i < bodies.size(); ++i) {
        auto vis = bodies[i]->GetVisualModel();
        if (!vis) continue;
        for (const auto& v : vis->GetShapeInstances()) {
            int kind;
            ChVector3d abc;
            if (auto c = std::dynamic_pointer_cast<ChVisualShapeCylinder>(v.shape)) {
                kind = 0;
                abc = ChVector3d(c->GetRadius(), c->GetHeight(), 0);
            } else if (auto e = std::dynamic_pointer_cast<ChVisualShapeEllipsoid>(v.shape)) {
                kind = 1;
                abc = e->GetSemiaxes();
            } else if (auto b = std::dynamic_pointer_cast<ChVisualShapeBox>(v.shape)) {
                kind = 2;
                abc = b->GetHalflengths();
            } else {
                return 3;
            }
            const auto& p = v.frame.GetPos();
            const auto& q = v.frame.GetRot();
            std::cout << which << ",shape," << i << ',' << kind << ',' << abc.x() << ',' << abc.y() << ',' << abc.z()
                      << ',' << p.x() << ',' << p.y() << ',' << p.z() << ',' << q.e0() << ',' << q.e1() << ','
                      << q.e2() << ',' << q.e3() << '\n';
        }
    }
    std::cout << which << ",lists," << parser.GetBodyList().size() << ',' << parser.GetJointList().size() << '\n';
    std::vector<std::string> names;
    for (const auto& b : parser.GetReport().bodies) names.push_back(b.first);
    for (const auto& j : parser.GetReport().joints) names.push_back(j.first);
    names.push_back("999");
    std::sort(names.begin(), names.end());
    names.erase(std::unique(names.begin(), names.end()), names.end());
    const auto& links = sys.GetLinks();
    for (const auto& n : names) {
        auto b = parser.GetReport().GetBody(n);
        auto j = parser.GetReport().GetJoint(n);
        long bi = -1, ji = -1;
        for (size_t i = 0; i < bodies.size(); ++i)
            if (b && bodies[i].get() == b.get()) bi = long(i);
        for (size_t i = 0; i < links.size(); ++i)
            if (j && links[i].get() == j.get()) ji = long(i);
        std::cout << which << ",getbody," << n << ',' << bi << '\n' << which << ",getjoint," << n << ',' << ji << '\n';
    }
    std::vector<std::string> all, entries;
    std::stringstream s(report.str());
    std::string l;
    auto flush = [&]() {
        std::sort(entries.begin(), entries.end());
        all.insert(all.end(), entries.begin(), entries.end());
        entries.clear();
    };
    while (std::getline(s, l)) {
        if (l.rfind("   name: ", 0) == 0) {
            entries.push_back(l);
        } else {
            flush();
            all.push_back(l);
        }
    }
    flush();
    for (const auto& x : all) std::cout << which << ",report," << x << '\n';
    std::stringstream c(console.str());
    while (std::getline(c, l)) std::cout << which << ",console," << l << '\n';
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -DCH_API_COMPILE_PARSERS \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    "$root/src/chrono_parsers/ChParserAdams.cpp" "$root/src/chrono_parsers/ChParserAdamsTokenizer.yy.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
models=({Revolute,Spherical}_Case0{1,2} {Prismatic,Cylindrical,Universal}_Case0{1,2,3})
deck="$here/../../../rust/tests/parser-adams-shapes.adm"
{
    for id in "${!models[@]}"; do
        "$tmp/reference" "$id" "$root/data/testing/joints/adams_models/test_${models[id]}.adm" loaded
    done
    "$tmp/reference" 13 "$deck" verbose
    "$tmp/reference" 14 "$deck" none
} > "$out/parser-adams-shapes.csv"
