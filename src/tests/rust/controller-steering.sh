#!/usr/bin/env bash
# Usage: bash src/tests/rust/controller-steering.sh BUILD OUT (shared Chrono_core)
# Headerless cpp.csv: rear, step, reset, time, dt, position xyz, rotation wxyz,
# speed error, sentinel xyz, target xyz, signed lateral error, raw and clipped
# steering, raw and clipped speed controller output.
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/steering.cpp" <<'CPP'
#include <cmath>
#include <iomanip>
#include <iostream>
#include <memory>
#include <vector>
#include "chrono/core/ChRotation.h"
#include "chrono/utils/ChUtils.h"
#include "chrono/utils/ChControllers.h"
#include "chrono_vehicle/utils/ChSteeringController.h"

using namespace chrono;

struct Steering : public vehicle::ChPathSteeringControllerPID {
    using ChPathSteeringControllerPID::ChPathSteeringControllerPID;
    double Error() const { return m_err; }
};

void Write(ChVector3d v) {
    std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
}

int main() {
    std::cout << std::setprecision(17);
    // demo_VEH_Controller_DLC ISO3888_1 left, 2 m vehicle, xmin -30, approach 30.
    std::vector<ChVector3d> knots{{-30,0,0}, {15,0,.1}, {45,4.825,.1}, {70,4.825,.1}, {95,.2,.1}, {210,.2,.1}};
    std::vector<ChVector3d> in, out;
    for (auto p : knots) {
        in.push_back(p - ChVector3d(25./3,0,0));
        out.push_back(p + ChVector3d(25./3,0,0));
    }
    auto path = std::make_shared<ChBezierCurve>(knots, in, out);
    for (int rear = 0; rear < 2; ++rear) {
        Steering steering(path);
        steering.SetLookAheadDistance(rear ? -5 : 5);
        steering.SetRearSteering(rear);
        steering.SetGains(.5, .025, .0625);
        utils::ChControllerPID speed(.4, .125, .03125);
        constexpr double step = .125;
        for (int i = 0; i <= 60; ++i) {
            const double t = i * step;
            const double x = -15 + (rear ? 60 - i : i) * 2.5;
            const double phase = (x-15) / 95 * CH_2PI;
            const double y = 1.65 * (1 - std::cos(phase)) + .8 * std::sin(2.5*t);
            const double yaw = .14 * std::sin(phase) + .08 * std::cos(3*t);
            const auto q = QuatFromAngleZ(yaw) * QuatFromAngleY(.05*std::sin(t));
            ChFrameMoving<> frame(ChVector3d(x, y, .6), q);
            bool reset = i == 0 || i == 30;
            if (reset) {
                steering.Reset(frame);
                speed.Reset();
            }
            const double error = 3.5*std::cos(t*2) - .25*t;
            double signal = steering.Advance(frame, t, step);
            double throttle = speed.GetOutput(error, t);
            std::cout << rear << ',' << i << ',' << reset << ',' << t << ',' << step;
            Write(frame.GetPos());
            std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3() << ',' << error;
            Write(steering.GetSentinelLocation());
            Write(steering.GetTargetLocation());
            std::cout << ',' << steering.Error() << ',' << signal << ',' << ChClamp(signal, -1., 1.)
                      << ',' << throttle << ',' << ChClamp(throttle, -1., 1.) << '\n';
        }
    }
}
CPP
# Link the actual vehicle PID controller without requiring other vehicle modules.
mkdir -p "$out/chrono_vehicle"
sed '/^@CHRONO_/d' "$root/src/chrono_vehicle/ChConfigVehicle.h.in" > "$out/chrono_vehicle/ChConfigVehicle.h"
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -ffunction-sections -fdata-sections -I"$root/src" \
    -I"$root/src/chrono/collision/bullet" -I"$build" -I"$out" -isystem "$eigen" "$out/steering.cpp" \
    "$root/src/chrono_vehicle/utils/ChSteeringController.cpp" "$root/src/chrono_vehicle/ChWorldFrame.cpp" \
    -Wl,--gc-sections -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/steering"
"$out/steering" > "$out/cpp.csv"
