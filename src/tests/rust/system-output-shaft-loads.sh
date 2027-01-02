#!/usr/bin/env bash
# Usage: bash system-output-shaft-loads.sh BUILD OUT
# Frame, shaft count, body-body load count, couple count, relative positions of each couple in order.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/system-output-shaft-loads.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/input_output/ChOutputASCII.h"
#include "chrono/physics/ChLoadContainer.h"
#include "chrono/physics/ChShaftsGear.h"
#include "chrono/physics/ChShaftsLoads.h"
#include "chrono/physics/ChShaftsTorsionSpring.h"
#include "chrono/physics/ChSystemNSC.h"
#include <iostream>
#include <sstream>
#include <string>
#include <vector>
using namespace chrono;

int main() {
    ChSystemNSC sys;
    auto a = chrono_types::make_shared<ChShaft>();
    auto b = chrono_types::make_shared<ChShaft>();
    a->SetPos(2);
    b->SetPos(-1);
    sys.AddShaft(a);
    sys.AddShaft(b);
    auto loads = chrono_types::make_shared<ChLoadContainer>();
    sys.Add(loads);
    auto write = [&](int frame) {
        std::stringstream text;
        ChOutputASCII db(text, ChOutput::Mode::FRAMES);
        sys.WriteOutput(frame, db);
        int shafts = 0, bushings = 0, couples = 0;
        std::vector<double> positions;
        std::string line;
        while (std::getline(text, line)) {
            shafts += line.rfind("Shaft ", 0) == 0;
            bushings += line.rfind("Body-body load ", 0) == 0;
            couples += line.rfind("Couple ", 0) == 0;
            if (line.rfind("  REL POS/VEL/ACC: ", 0) == 0)
                positions.push_back(std::stod(line.substr(line.find(':') + 1)));
        }
        if (couples != static_cast<int>(positions.size()))
            throw std::runtime_error("Missing relative coordinates");
        std::cout << frame << ',' << shafts << ',' << bushings << ',' << couples;
        for (double pos : positions)
            std::cout << ',' << pos;
        std::cout << '\n';
    };
    write(0);
    loads->Add(chrono_types::make_shared<ChShaftsTorsionSpringDamper>(a, b, 12, 1));
    write(1);
    auto gear = chrono_types::make_shared<ChShaftsGear>();
    gear->Initialize(a, b);
    gear->SetTransmissionRatio(2);
    sys.Add(gear);
    write(2);
    loads->Add(chrono_types::make_shared<ChShaftsElasticGear>(a, b, 20, 2, 0.5, -2));
    write(3);
    auto spring = chrono_types::make_shared<ChShaftsTorsionSpring>();
    spring->Initialize(b, a);
    spring->SetTorsionalStiffness(10);
    sys.Add(spring);
    write(4);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/cpp.csv"
