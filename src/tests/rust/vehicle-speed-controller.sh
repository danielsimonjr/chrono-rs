#!/usr/bin/env bash
# Usage: bash src/tests/rust/vehicle-speed-controller.sh BUILD OUT (shared Chrono_core)
# Headerless cpp.csv from the real ChSpeedControllerPID, two row shapes:
#   controller, step, reset, collecting, time, step size, rotation wxyz,
#   velocity xyz, target speed, output, current speed, error, its derivative
#   and its integral
#   9, line, the three tab-separated fields of the WriteOutputFile text
# Controller 0 reads its gains from a JSON file, controller 1 uses SetGains.
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/gains.json" <<'JSON'
{ "Gains": { "Kp": 0.4, "Ki": 0.125, "Kd": 0.03125 } }
JSON
cat > "$out/speed.cpp" <<'CPP'
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>
#include "chrono/core/ChRotation.h"
#include "chrono_vehicle/utils/ChSpeedController.h"

using namespace chrono;

struct Speed : public vehicle::ChSpeedControllerPID {
    using ChSpeedControllerPID::ChSpeedControllerPID;
    double E() const { return m_err; }
    double D() const { return m_errd; }
    double I() const { return m_erri; }
};

int main(int argc, char** argv) {
    const std::string dir = argv[1];
    std::cout << std::setprecision(17);
    // Both destructors delete m_csv (ChSpeedController.cpp lines 37 and 105),
    // so a controller that collected data is never destroyed here.
    std::cout.setstate(std::ios::failbit);  // the file constructor prints its gains
    Speed& json = *new Speed(dir + "/gains.json");
    std::cout.clear();
    Speed set;
    set.SetGains(0.8, -0.05, 0.02);
    Speed* controllers[2] = {&json, &set};
    for (int c = 0; c < 2; ++c) {
        Speed& pid = *controllers[c];
        double time = 0;
        for (int i = 0; i <= 40; ++i) {
            const double step = (i % 3 == 0) ? 0.05 : 0.1 + 0.025 * (i % 4);
            const double yaw = 0.7 * std::sin(0.3 * i) + c;
            const auto q = QuatFromAngleZ(yaw) * QuatFromAngleY(0.08 * std::cos(0.5 * i));
            // Forward speed crosses zero, is exactly zero at step 17 and has
            // lateral and vertical parts.
            const double u = (i == 17) ? 0.0 : 6 - 0.4 * i + 1.5 * std::sin(0.9 * i);
            ChVector3d v = q.Rotate(ChVector3d(u, 0.6 * std::cos(i), (i == 17) ? 0.0 : 0.2));
            if (i == 17)
                v = q.Rotate(ChVector3d(0, 0.6 * std::cos(i), 0));
            ChFrameMoving<> frame(ChVector3d(i, -2, 0.5), q);
            frame.SetPosDt(v);
            const bool reset = i == 0 || i == 23;
            if (reset)
                pid.Reset(frame);
            if (c == 0 && (i == 5 || i == 27))
                pid.StartDataCollection();
            if (c == 0 && i == 13)
                pid.StopDataCollection();
            const double target = i < 20 ? 5.0 : (i < 30 ? -2.5 : 0.0);
            const double output = pid.Advance(frame, target, time, step);
            std::cout << c << ',' << i << ',' << reset << ',' << pid.IsDataCollectionEnabled() << ',' << time << ','
                      << step << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3() << ',' << v.x()
                      << ',' << v.y() << ',' << v.z() << ',' << target << ',' << output << ','
                      << pid.GetCurrentSpeed() << ',' << pid.E() << ',' << pid.D() << ',' << pid.I() << '\n';
            time += step;
        }
    }
    json.WriteOutputFile(dir + "/log.txt");
    set.WriteOutputFile(dir + "/never.txt");
    std::ifstream log(dir + "/log.txt");
    std::string line;
    for (int n = 0; std::getline(log, line); ++n) {
        // Every value ends with a tab; the last one ends the CSV row.
        std::cout << "9," << n << ',';
        for (size_t k = 0; k + 1 < line.size(); ++k)
            std::cout << (line[k] == '\t' ? ',' : line[k]);
        std::cout << '\n';
    }
    // SetGains is the only way to change the gains, so the second controller
    // never writes a file.
    std::cerr << "never.txt exists: " << std::ifstream(dir + "/never.txt").good() << '\n';
}
CPP
mkdir -p "$out/chrono_vehicle"
sed '/^@CHRONO_/d' "$root/src/chrono_vehicle/ChConfigVehicle.h.in" > "$out/chrono_vehicle/ChConfigVehicle.h"
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -ffunction-sections -fdata-sections -I"$root/src" \
    -I"$root/src/chrono/collision/bullet" -I"$root/src/chrono_thirdparty" -I"$build" -I"$out" -isystem "$eigen" \
    "$out/speed.cpp" "$root/src/chrono_vehicle/utils/ChSpeedController.cpp" \
    -Wl,--gc-sections -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/speed"
"$out/speed" "$out" > "$out/cpp.csv"
