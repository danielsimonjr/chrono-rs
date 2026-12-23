#!/usr/bin/env bash
# Usage: bash interactive-driver.sh BUILD OUT (shared Chrono_core and Chrono_vehicle)
# Run the real ChInteractiveDriver (on the generic double-wishbone vehicle, which the driver only holds) through a
# fixed script of key actions, mode changes and Advance calls. The targets are private and are read with
# -fno-access-control.
# Headerless cpp.csv, one row per run of one action repeated:
#   case, action, repeat count, argument, input mode (0 lock, 1 keyboard, 2 joystick), keyboard mode (0 cumulative,
#   1 held), the steering, throttle, braking and clutch targets, then GetSteering, GetThrottle, GetBraking, GetClutch.
# Actions: 0 IncreaseThrottle, 1 DecreaseThrottle, 2 SteeringLeft, 3 SteeringRight, 4 IncreaseClutch,
#   5 DecreaseClutch, 6 SteeringCenter, 7 ReleasePedals, 8 Advance(argument), 9 SetInputMode(argument),
#   10 SetKeyboardMode(argument), 11 SetDefaultKeyboardMode(argument), 12 SetKeyState(key = argument / 2, pressed =
#   argument % 2) with the keys THROTTLE, BRAKE, STEER_LEFT, STEER_RIGHT, CLUTCH, 13 ReleaseAllKeys,
#   14 SetStepsize(argument), 15 SetGains(argument, 2 argument, argument / 2, 3 argument), 16 SetSteeringDelta(argument),
#   SetThrottleDelta(2 argument), SetBrakingDelta(argument / 2) and SetClutchDelta(3 argument).
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
here=$(cd "$(dirname "$0")" && pwd)
repo=$(cd "$here/../../.." && pwd)
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
abi=${CH_REF_ABI_FLAGS:-}
cat > "$out/driver.cpp" <<'CPP'
#include <fstream>
#include <iomanip>
#include <stdexcept>
#include <string>
#include <vector>
#include "chrono/core/ChDataPath.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/driver/ChInteractiveDriver.h"
#include "chrono_vehicle/wheeled_vehicle/vehicle/WheeledVehicle.h"

using namespace chrono;
using namespace chrono::vehicle;

struct Run {
    int action;
    int count;
    double arg;
};

int main(int argc, char** argv) {
    if (argc < 3)
        throw std::runtime_error("usage: driver CSV DATA_ROOT");
    std::ofstream csv(argv[1]);
    csv << std::setprecision(17);
    SetChronoDataPath(std::string(argv[2]) + "/");
    SetVehicleDataPath(std::string(argv[2]) + "/vehicle/");
    WheeledVehicle vehicle(GetVehicleDataFile("generic/vehicle/Vehicle_DoubleWishbones.json"));
    const std::vector<std::vector<Run>> scripts = {
        // Cumulative keys, clamps, the braking coupling of the throttle keys, and Advance with steps that are and
        // are not multiples of the internal step.
        {{2, 7, 0},   {0, 3, 0},    {8, 1, 0.0125}, {1, 1, 0},     {1, 1, 0},   {8, 1, 0.5},   {1, 40, 0},
         {8, 1, 0.3}, {0, 70, 0},   {8, 1, 2.0},    {3, 120, 0},   {8, 1, 0.75}, {4, 60, 0},   {5, 13, 0},
         {8, 1, 0.0105}, {6, 1, 0}, {8, 1, 0.2},    {7, 1, 0},     {8, 1, 0.33}, {8, 1, 0},    {8, 1, -0.1},
         {1, 40, 0},   {0, 5, 0},    {8, 1, 0.1}},
        // Gains, increments and the internal step; lock and joystick modes; keyboard mode switches.
        {{15, 1, 2.5},  {16, 1, 0.07}, {14, 1, 0.004}, {2, 5, 0},   {0, 4, 0},    {8, 1, 0.05},  {9, 1, 2},
         {2, 3, 0},     {8, 1, 0.5},   {9, 1, 1},      {8, 1, 0.5}, {9, 1, 0},    {8, 1, 0.1},   {0, 2, 0},
         {14, 1, 0.03}, {8, 1, 0.1},   {11, 1, 1},     {12, 1, 1},  {8, 1, 0.25}, {12, 1, 3},    {8, 1, 0.25},
         {12, 1, 5},    {12, 1, 9},    {8, 1, 0.4},    {12, 1, 7},  {8, 1, 0.2},  {13, 1, 0},    {8, 1, 0.6},
         {12, 1, 1},    {12, 1, 5},    {6, 1, 0},      {8, 1, 0.1}, {7, 1, 0},    {8, 1, 0.1},   {10, 1, 1},
         {10, 1, 0},    {11, 1, 1},    {2, 4, 0},      {8, 1, 0.2}, {16, 1, 0.5}, {0, 3, 0},     {1, 1, 0},
         {15, 1, 0},    {8, 1, 1.0}}};
    for (size_t c = 0; c < scripts.size(); c++) {
        ChInteractiveDriver d(vehicle);
        for (const auto& r : scripts[c]) {
            for (int k = 0; k < r.count; k++) {
                switch (r.action) {
                    case 0: d.IncreaseThrottle(); break;
                    case 1: d.DecreaseThrottle(); break;
                    case 2: d.SteeringLeft(); break;
                    case 3: d.SteeringRight(); break;
                    case 4: d.IncreaseClutch(); break;
                    case 5: d.DecreaseClutch(); break;
                    case 6: d.SteeringCenter(); break;
                    case 7: d.ReleasePedals(); break;
                    case 8: d.Advance(r.arg); break;
                    case 9: d.SetInputMode(ChInteractiveDriver::InputMode(int(r.arg))); break;
                    case 10: d.SetKeyboardMode(ChInteractiveDriver::KeyboardMode(int(r.arg))); break;
                    case 11: d.SetDefaultKeyboardMode(ChInteractiveDriver::KeyboardMode(int(r.arg))); break;
                    case 12:
                        d.SetKeyState(ChInteractiveDriver::InputKey(int(r.arg) / 2), int(r.arg) % 2 == 1);
                        break;
                    case 13: d.ReleaseAllKeys(); break;
                    case 14: d.SetStepsize(r.arg); break;
                    case 15: d.SetGains(r.arg, 2 * r.arg, r.arg / 2, 3 * r.arg); break;
                    case 16:
                        d.SetSteeringDelta(r.arg);
                        d.SetThrottleDelta(2 * r.arg);
                        d.SetBrakingDelta(r.arg / 2);
                        d.SetClutchDelta(3 * r.arg);
                        break;
                }
            }
            csv << c << ',' << r.action << ',' << r.count << ',' << r.arg << ',' << int(d.GetInputMode()) << ','
                << int(d.GetKeyboardMode()) << ',' << d.m_steering_target << ',' << d.m_throttle_target << ','
                << d.m_braking_target << ',' << d.m_clutch_target << ',' << d.GetSteering() << ','
                << d.GetThrottle() << ',' << d.GetBraking() << ',' << d.GetClutch() << '\n';
        }
    }
}
CPP
mkdir -p "$out/chrono_vehicle"
sed '/^@CHRONO_/d' "$root/src/chrono_vehicle/ChConfigVehicle.h.in" > "$out/chrono_vehicle/ChConfigVehicle.h"
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -fno-access-control $abi -ffunction-sections -fdata-sections \
    -I"$root/src" -I"$here" -I"$root/src/chrono/collision/bullet" -I"$build" -I"$out" -isystem "$eigen" \
    "$out/driver.cpp" -Wl,--gc-sections -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core \
    -o "$out/driver"
"$out/driver" "$out/cpp.csv" "$repo/data" > "$out/log.txt" 2>&1
