#!/usr/bin/env bash
# Usage: bash parser-opensim-shapes.sh BUILD OUT
# Use Chrono_core plus the in-tree OpenSim parser on the cases of
# rust/tests/parser-opensim-shapes.txt: each case names a deck and the parser
# settings (contact material, collision families, visualization type, verbose
# output, contact method and the file name, which gives the mesh folder).
# Each case runs in its own process, because ChParserOpenSim keeps the shape
# table of initShapes in a file-static map (ChParserOpenSim.cpp:693).
# Rows: case, then
#   body,i,collision enabled,family group,family mask
#   collision,i,radius,height,frame XYZ WXYZ          (each collision cylinder)
#   material,i,friction,restitution[,E,nu,kn,gn,kt,gt] (material of the shapes)
#   mesh,i,file | sphere,i,radius,frame,RGB | cylinder,i,radius,height,frame,RGB
#   report,LINE   the text of PrintReport; the entry lines of each section are
#                 sorted, because the report maps are unordered
#   console,LINE  the console text of Parse, without the line that prints two
#                 node addresses (ChParserOpenSim.cpp:159)
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
yaml=${YAML_CPP_INCLUDE_DIR:-$root/src/chrono_thirdparty/yaml-cpp/include}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/parser-opensim-shapes.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
here=$(cd "$(dirname "$0")" && pwd)
tests="$here/../../../rust/tests"
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono_parsers/ChParserOpenSim.h"
#include "chrono/assets/ChVisualShapeCylinder.h"
#include "chrono/assets/ChVisualShapeModelFile.h"
#include "chrono/assets/ChVisualShapeSphere.h"
#include "chrono/collision/ChCollisionShapeCylinder.h"
#include "chrono/physics/ChContactMaterialSMC.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChSystemSMC.h"
#include <algorithm>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <sstream>
#include <string>
#include <vector>
using namespace chrono;
using chrono::parsers::ChParserOpenSim;
static std::vector<std::string> split(const std::string& line) {
    std::vector<std::string> f;
    std::stringstream s(line);
    std::string x;
    while (std::getline(s, x, ',')) f.push_back(x);
    return f;
}
static void frame(const ChFramed& f) {
    const auto& p = f.GetPos();
    const auto& q = f.GetRot();
    std::cout << ',' << p.x() << ',' << p.y() << ',' << p.z() << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ','
              << q.e3();
}
static void color(const std::shared_ptr<ChVisualShape>& s) {
    const auto& c = s->GetMaterial(0)->GetDiffuseColor();
    std::cout << ',' << double(c.R) << ',' << double(c.G) << ',' << double(c.B);
}
static void lines(const std::string& tag, const std::string& text, int which, bool sort_entries) {
    std::vector<std::string> all, entries;
    std::stringstream s(text);
    std::string l;
    auto flush = [&]() {
        if (sort_entries) std::sort(entries.begin(), entries.end());
        all.insert(all.end(), entries.begin(), entries.end());
        entries.clear();
    };
    while (std::getline(s, l)) {
        if (l.rfind("0x", 0) == 0 && l.find_first_not_of("0123456789abcdefx") == std::string::npos) continue;
        if (sort_entries && l.rfind("   name: ", 0) == 0) {
            entries.push_back(l);
        } else {
            flush();
            all.push_back(l);
        }
    }
    flush();
    for (const auto& x : all) std::cout << which << ',' << tag << ',' << x << '\n';
}
int main(int argc, char** argv) {
    if (argc != 3) return 1;
    const int which = std::stoi(argv[1]);
    std::ifstream program(argv[2]);
    std::string line, file;
    std::vector<std::string> settings;
    bool inside = false;
    while (std::getline(program, line)) {
        auto f = split(line);
        if (f[0] == "case") {
            inside = std::stoi(f[1]) == which;
        } else if (inside) {
            settings.push_back(line);
        }
    }
    ChParserOpenSim parser;
    bool smc = false;
    for (const auto& s : settings) {
        auto f = split(s);
        if (f[0] == "friction") parser.SetContactFrictionCoefficient(std::stof(f[1]));
        else if (f[0] == "restitution") parser.SetContactRestitutionCoefficient(std::stof(f[1]));
        else if (f[0] == "properties") parser.SetContactMaterialProperties(std::stof(f[1]), std::stof(f[2]));
        else if (f[0] == "coefficients")
            parser.SetContactMaterialCoefficients(std::stof(f[1]), std::stof(f[2]), std::stof(f[3]), std::stof(f[4]));
        else if (f[0] == "collision") parser.EnableCollision(f[1] == "1");
        else if (f[0] == "families") parser.SetCollisionFamilies(std::stoi(f[1]), std::stoi(f[2]));
        else if (f[0] == "visualization")
            parser.SetVisualizationType(f[1] == "mesh"         ? ChParserOpenSim::VisType::MESH
                                        : f[1] == "primitives" ? ChParserOpenSim::VisType::PRIMITIVES
                                                               : ChParserOpenSim::VisType::NONE);
        else if (f[0] == "verbose") parser.SetVerbose(f[1] == "1");
        else if (f[0] == "method") smc = f[1] == "smc";
        else if (f[0] == "file") file = s.substr(5);
        else return 2;
    }
    std::unique_ptr<ChSystem> system;
    if (smc) system = std::make_unique<ChSystemSMC>();
    else system = std::make_unique<ChSystemNSC>();
    std::ostringstream console;
    auto* saved = std::cout.rdbuf(console.rdbuf());
    parser.Parse(*system, file);
    std::ostringstream report;
    std::cout.rdbuf(report.rdbuf());
    parser.PrintReport();
    std::cout.rdbuf(saved);
    std::cout << std::setprecision(17);
    int i = 0;
    for (const auto& b : system->GetBodies()) {
        auto model = b->GetCollisionModel();
        std::cout << which << ",body," << i << ',' << b->IsCollisionEnabled() << ','
                  << (model ? model->GetFamilyGroup() : 1) << ',' << (model ? model->GetFamilyMask() : 0x7FFF) << '\n';
        if (model) {
            for (const auto& c : model->GetShapeInstances()) {
                auto cyl = std::dynamic_pointer_cast<ChCollisionShapeCylinder>(c.shape);
                if (!cyl) return 3;
                std::cout << which << ",collision," << i << ',' << cyl->GetRadius() << ',' << cyl->GetHeight();
                frame(c.frame);
                std::cout << '\n';
            }
            if (!model->GetShapeInstances().empty()) {
                auto m = model->GetShapeInstance(0).shape->GetMaterial();
                std::cout << which << ",material," << i << ',' << double(m->GetSlidingFriction()) << ','
                          << double(m->GetRestitution());
                if (auto s = std::dynamic_pointer_cast<ChContactMaterialSMC>(m))
                    std::cout << ',' << double(s->GetYoungModulus()) << ',' << double(s->GetPoissonRatio()) << ','
                              << double(s->GetKn()) << ',' << double(s->GetGn()) << ',' << double(s->GetKt()) << ','
                              << double(s->GetGt());
                std::cout << '\n';
            }
        }
        if (auto vis = b->GetVisualModel()) {
            for (const auto& v : vis->GetShapeInstances()) {
                if (auto m = std::dynamic_pointer_cast<ChVisualShapeModelFile>(v.shape)) {
                    std::cout << which << ",mesh," << i << ',' << m->GetFilename() << '\n';
                } else if (auto s = std::dynamic_pointer_cast<ChVisualShapeSphere>(v.shape)) {
                    std::cout << which << ",sphere," << i << ',' << s->GetRadius();
                    frame(v.frame);
                    color(v.shape);
                    std::cout << '\n';
                } else if (auto c = std::dynamic_pointer_cast<ChVisualShapeCylinder>(v.shape)) {
                    std::cout << which << ",cylinder," << i << ',' << c->GetRadius() << ',' << c->GetHeight();
                    frame(v.frame);
                    color(v.shape);
                    std::cout << '\n';
                } else {
                    return 4;
                }
            }
        }
        ++i;
    }
    lines("report", report.str(), which, true);
    lines("console", console.str(), which, false);
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -DCH_API_COMPILE_PARSERS \
    -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" -isystem "$yaml" "$tmp/reference.cpp" \
    "$root/src/chrono_parsers/ChParserOpenSim.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
program="$tests/parser-opensim-shapes.txt"
: > "$out/parser-opensim-shapes.csv"
while IFS=, read -r tag which deck; do
    [ "$tag" = case ] || continue
    file=$(awk -F, -v c="$which" '$1=="case"{on=($2==c)} on&&$1=="file"{print substr($0,6)}' "$program")
    run="$tmp/run$which"
    case "$file" in
        /*) run="$tmp/root$which"; target="$run$file" ;;
        *) target="$run/$file" ;;
    esac
    mkdir -p "$run" "$(dirname "$target")"
    cp "$tests/$deck" "$target"
    if [[ "$file" == /* ]]; then
        # An absolute name: run in a private root through a relative copy of the program.
        sed "s|^file,/|file,|" "$program" > "$run/program.txt"
        (cd "$run" && "$tmp/reference" "$which" "$run/program.txt") >> "$out/parser-opensim-shapes.csv"
    else
        (cd "$run" && "$tmp/reference" "$which" "$program") >> "$out/parser-opensim-shapes.csv"
    fi
done < "$program"
