#!/usr/bin/env bash
# Usage: bash system-output-torsion.sh BUILD OUT
# ChSystem::StateScatter with two free bodies and a ChLinkRSDA, followed
# by WriteOutput. No dynamics step. Columns are sample, time, rotor q0 and
# q3, two local Z velocities, unwrapped angle, relative rate and torque.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/system-output-torsion.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChLinkRSDA.h"
#include "chrono/input_output/ChOutputASCII.h"
#include <iomanip>
#include <iostream>
#include <sstream>

using namespace chrono;
int main() {
    ChSystemNSC sys;
    auto a = chrono_types::make_shared<ChBody>();
    auto b = chrono_types::make_shared<ChBody>();
    sys.AddBody(a);
    sys.AddBody(b);
    auto spring = chrono_types::make_shared<ChLinkRSDA>();
    spring->Initialize(a, b, ChFramed(VNULL, QUNIT));
    spring->SetSpringCoefficient(3.);
    spring->SetDampingCoefficient(0.125);
    spring->SetActuatorTorque(0.5);
    spring->SetName("coil");
    sys.AddLink(spring);
    sys.Setup();
    if (sys.GetNumCoordsPosLevel() != 14 || sys.GetNumCoordsVelLevel() != 12)
        return 1;
    ChState x(14, &sys);
    ChStateDelta v(12, &sys);
    x.setZero(14, &sys);
    v.setZero(12, &sys);
    x(3) = 1.;
    std::cout << std::setprecision(17);
    for (int i = 0; i <= 60; ++i) {
        // More than a full turn in either direction, then back to rest.
        int index = i <= 15 ? i : i <= 45 ? 30 - i : i - 60;
        auto q = QuatFromAngleZ(index * 0.48);
        x(10) = q.e0();
        x(13) = q.e3();
        v(5) = i % 2 ? 0.25 : 0.;
        v(11) = i == 0 || i == 60 ? 0. : i > 15 && i <= 45 ? -3. : 3.;
        double time = i * 0.125;
        sys.StateScatter(x, v, time, UpdateFlags::UPDATE_ALL);
        std::stringstream text;
        text << std::setprecision(17);
        ChOutputASCII db(text, ChOutput::Mode::FRAMES);
        sys.WriteOutput(i, db);
        std::string key;
        while (text >> key && key != "RSDA") {}
        double angle, speed, torque;
        if (!(text >> key >> key) || key != "'coil'" || !(text >> key >> angle >> speed) ||
            key != "ANG/VEL:" || !(text >> key >> torque) || key != "TORQUE:")
            return 2;
        std::cout << i << ',' << time << ',' << x(10) << ',' << x(13) << ',' << v(5) << ',' << v(11)
                  << ',' << angle << ',' << speed << ',' << torque << '\n';
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/cpp.csv"
