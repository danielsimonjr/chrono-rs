#!/usr/bin/env bash
# Usage: bash models-sedan-driver.sh BUILD OUT
# sedan::Sedan_AIDriver and sedan::Sedan_BrakeShafts. OUT/driver.csv, headerless, 17 digits:
#   0, GetMaxBrakingTorque (N m), GetShaftInertia (kg m2) of Sedan_BrakeShafts;
#   1, front and rear wheel angle (rad), CalculateSteering;
#   2, time (s), longitudinal acceleration (m/s2), front and rear angle, step (s), forward speed of the vehicle (m/s), then
#     steering, throttle and braking after Synchronize and Advance of one driver on a Sedan_Vehicle whose chassis gets the
#     speed (no dynamics step). The last target speeds are below the speed, so the driver brakes;
#   3, the values of 2 for a second driver with the target speed 0: it brakes after a throttle above and after one below
#     its threshold.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono build directory with Chrono_vehicle}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/models-sedan-driver.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/main.cpp" <<'CPP'
#include <cmath>
#include <cstdio>
#include <string>

#include "chrono_models/vehicle/sedan/Sedan_AIDriver.h"
#include "chrono_models/vehicle/sedan/Sedan_BrakeShafts.h"
#include "chrono_models/vehicle/sedan/Sedan_Vehicle.h"

using namespace chrono;
using namespace chrono::vehicle;

int main(int, char** argv) {
    FILE* f = std::fopen((std::string(argv[1]) + "/driver.csv").c_str(), "w");
    if (!f)
        return 1;
    sedan::Sedan_BrakeShafts brake("brake");
    std::fprintf(f, "0,%.17g,%.17g\n", brake.GetMaxBrakingTorque(), brake.GetShaftInertia());
    sedan::Sedan_Vehicle vehicle(false, BrakeType::SHAFTS);
    vehicle.Initialize(ChCoordsys<>(ChVector3d(0, 0, 0.5), QUNIT));
    sedan::Sedan_AIDriver driver(vehicle);
    for (double front : {-1.0, -0.63, -0.2, 0.0, 0.05, 0.315, 0.63, 0.9})
        for (double rear : {0.0, 0.3})
            std::fprintf(f, "1,%.17g,%.17g,%.17g\n", front, rear, driver.CalculateSteering(front, rear));
    double speed = 0;
    for (int i = 1; i <= 40; i++) {
        const double step = 0.05, t = i * step, acc = i <= 20 ? 1.5 : -2.5;
        const double front = 0.4 * std::sin(3 * t), rear = 0.1 * std::cos(t);
        speed += 0.05 * (i <= 15 ? 1.1 : i <= 30 ? 0.9 : -0.6);
        auto body = vehicle.GetChassisBody();
        body->SetPosDt(ChVector3d(speed, 0, 0));
        body->SetAngVelParent(ChVector3d(0, 0, 0));
        vehicle.GetSystem()->Update(t, UpdateFlags::UPDATE_ALL);
        driver.ChAIDriver::Synchronize(t, acc, front, rear);
        driver.Advance(step);
        const auto in = driver.GetInputs();
        std::fprintf(f, "2,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g\n", t, acc, front, rear, step, speed,
                     in.m_steering, in.m_throttle, in.m_braking);
    }
    sedan::Sedan_AIDriver second(vehicle);
    int i = 0;
    for (double v : {-0.3125, 0.01, -0.1875, 0.01}) {
        const double step = 0.05, t = ++i * step;
        vehicle.GetChassisBody()->SetPosDt(ChVector3d(v, 0, 0));
        vehicle.GetSystem()->Update(t, UpdateFlags::UPDATE_ALL);
        second.ChAIDriver::Synchronize(t, 0, 0, 0);
        second.Advance(step);
        const auto in = second.GetInputs();
        std::fprintf(f, "3,%.17g,0,0,0,%.17g,%.17g,%.17g,%.17g,%.17g\n", t, step, v, in.m_steering, in.m_throttle, in.m_braking);
    }
    return std::fclose(f);
}
CPP
models="$root/src/chrono_models/vehicle/sedan"
flags=(-std=c++17 -O1 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include"
    -I"$build" -isystem "$eigen")
sources=("$tmp/main.cpp")
libraries=(-lChrono_vehicle -lChrono_core -ldl)
if [ -e "$build/lib/libChronoModels_vehicle.so" ]; then
    libraries=(-lChronoModels_vehicle "${libraries[@]}")
else
    flags+=(-DCH_API_COMPILE_MODELS)
    while IFS= read -r file; do sources+=("$file"); done < <(find "$models" -name '*.cpp' | sort)
fi
"${CXX:-$compiler}" "${flags[@]}" "${sources[@]}" -L"$build/lib" -Wl,-rpath,"$build/lib" "${libraries[@]}" -o "$tmp/reference"
"$tmp/reference" "$out" > "$tmp/log"
