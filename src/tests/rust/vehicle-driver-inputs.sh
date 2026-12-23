#!/usr/bin/env bash
# Usage: bash src/tests/rust/vehicle-driver-inputs.sh BUILD OUT (shared Chrono_core and Chrono_vehicle)
# Headerless cpp.csv from the real ChDriver: step, requested steering, throttle, braking and
# clutch (SetSteering, SetThrottle, SetBraking, SetClutch), GetInputs steering, throttle, braking,
# clutch, then the inputs of a second driver after WriteCheckpoint (ASCII) by the first and
# ReadCheckpoint (six significant digits).
set -euo pipefail
build=$(realpath "${1:?Provide Chrono shared build directory with Chrono_vehicle}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/driver.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <limits>
#include "chrono/physics/ChSystemNSC.h"
#include "chrono_vehicle/ChDriver.h"
#include "chrono_vehicle/ChVehicle.h"

using namespace chrono;
using namespace chrono::vehicle;

struct Vehicle : public ChVehicle {
    Vehicle(ChSystem* sys) : ChVehicle("vehicle", sys) {}
    std::string GetTemplateName() const override { return "Test"; }
    void InitializeInertiaProperties() override {}
    void UpdateInertiaProperties() override {}
};

int main(int argc, char** argv) {
    std::string file = argc > 1 ? argv[1] : "driver.txt";
    std::cout << std::setprecision(17);
    ChSystemNSC sys;
    Vehicle vehicle(&sys);
    ChDriver driver(vehicle);
    const double sets[][4] = {{0, 0, 0, 0},           {0.25, 0.5, 0.75, 1},   {-2, 2, -1, 3},
                              {1.5, -0.5, 1.0000001, -1e-300}, {-1, 0, 1, 0},  {1e308, -1e308, 1e308, -1e308},
                              {-0.0, -0.0, -0.0, -0.0},        {1.0 / 3, 2.0 / 3, 1e-7, 0.999999949},
                              {-0.123456789012, 0.98765432109, 0.5000005, 0.1234565}};
    int step = 0;
    for (const auto& s : sets) {
        driver.SetSteering(s[0]);
        driver.SetThrottle(s[1]);
        driver.SetBraking(s[2]);
        driver.SetClutch(s[3]);
        auto in = driver.GetInputs();
        driver.WriteCheckpoint(ChCheckpoint::Format::ASCII, file);
        ChDriver copy(vehicle);
        copy.ReadCheckpoint(ChCheckpoint::Format::ASCII, file);
        auto c = copy.GetInputs();
        std::cout << step++ << ',' << s[0] << ',' << s[1] << ',' << s[2] << ',' << s[3] << ',' << in.m_steering << ','
                  << in.m_throttle << ',' << in.m_braking << ',' << in.m_clutch << ',' << c.m_steering << ','
                  << c.m_throttle << ',' << c.m_braking << ',' << c.m_clutch << '\n';
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" \
    -I"$build/src" -isystem "$eigen" "$out/driver.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" \
    -lChrono_vehicle -lChrono_core -o "$out/driver"
"$out/driver" "$out/driver.txt" > "$out/cpp.csv"
