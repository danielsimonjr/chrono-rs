#!/usr/bin/env bash
# Usage: bash system-output-auxref.sh BUILD OUT
# Read the actual ChSystem ASCII output of a ChBodyAuxRef with the
# corrections in #913. Each row is frame then COM and REF. Each frame
# has position, quaternion, linear and angular velocity, and both accelerations.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/system-output-auxref.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/physics/ChBodyAuxRef.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/input_output/ChOutputASCII.h"
#include <algorithm>
#include <iomanip>
#include <iostream>
#include <sstream>

using namespace chrono;

int main() {
    ChSystemNSC sys;
    auto body = chrono_types::make_shared<ChBodyAuxRef>();
    body->SetFrameRefToCOM(ChFramed(VECT_X, QUNIT));
    sys.AddBody(body);
    std::cout << std::setprecision(17);
    for (int frame = 0; frame < 6; ++frame) {
        if (frame < 3) {
            const double gravity[] = {-2., 4., 0.};
            sys.SetGravitationalAcceleration({0, 0, gravity[frame]});
            sys.Update(sys.GetChTime(), UpdateFlags::UPDATE_ALL);
            sys.DoStepDynamics(0.125);
        } else if (frame == 3) {
            body->SetPosDt({1, 2, 3});
            body->SetAngVelParent({0, 0, 2});
            body->SetPosDt2({4, 5, 6});
            body->SetAngAccParent({0, 0, 3});
        } else if (frame == 4) {
            body->SetFrameRefToCOM(ChFramed({0, 2, 0}, ChQuaterniond(0, 1, 0, 0)));
        } else {
            body->SetFrameRefToCOM(ChFramed(VNULL, QUNIT));
        }
        std::stringstream text;
        text << std::setprecision(17);
        ChOutputASCII db(text, ChOutput::Mode::FRAMES);
        sys.WriteOutput(frame, db);
        std::cout << frame;
        int fields = 0;
        std::string line;
        while (std::getline(text, line)) {
            if (line.find("  COM ") != 0 && line.find("  REF ") != 0)
                continue;
            std::replace(line.begin(), line.end(), '|', ' ');
            std::istringstream data(line.substr(line.find(':') + 1));
            double value;
            while (data >> value) {
                std::cout << ',' << value;
                ++fields;
            }
        }
        if (fields != 38)
            return 1;
        std::cout << '\n';
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$tmp/frames.csv"
# A stale reference frame reports the previous acceleration on frame 0
# and does not move with the new mounting on frame 4.
awk -F, 'NF != 39 || /nan|inf/ {exit 1}
    NR == 1 && ($17 != -2 || $36 != -2) {exit 1}
    NR == 5 && ($22 != 2 || $28 != -3) {exit 1}
    END {if (NR != 6) exit 1}' "$tmp/frames.csv"
cp "$tmp/frames.csv" "$out/cpp.csv"
