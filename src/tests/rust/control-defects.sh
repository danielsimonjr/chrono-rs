#!/usr/bin/env bash
# Usage: bash src/tests/rust/control-defects.sh BUILD OUT (shared Chrono_core, Chrono_vehicle and ChronoModels_vehicle)
# Reproduces the defects of the compiled steering and speed controllers that the Rust port does not copy.
# Headerless cpp.csv, one scenario per id. Columns after `id,step`:
#   1 pure pursuit: x, y, yaw, compiled output, output with the documented target and angle, expected output,
#     cross-product area in m^2, signed angle in rad, tracked target x.
#     The path is the world X axis, the speed 5 m/s, the preview distance 4 m, the wheel base 2.8 m, the limit 0.5 rad.
#   2 ChPathFollowerDriverSR: x, y, yaw, speed, steering of the compiled driver, steering with the documented arguments.
#   3 SR gains and reset: x, y, yaw, speed, output when the gains are set before Reset, output when set after Reset.
#   4 SR on a closed path: exit status of the compiled Advance under a time limit (124: no return), expected 0.
#   5 XT heading: horizontal speed, controller output (compiled), output with the documented heading error.
#   6 Stanley timer: time, compiled output, output of a model whose timer clears the integral as the header says.
#   7 adaptive speed controller: distance, compiled output, output with the documented distance scaling.
#   8 adaptive speed controller with a zero time gap: output of that call, then 1 when the next call with a valid
#     time gap returns NaN because the stored error is NaN.
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
here=$(cd "$(dirname "$0")" && pwd)
repo=$(cd "$here/../../.." && pwd)
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
abi=${CH_REF_ABI_FLAGS:-}
limit=${CH_REF_LOOP_LIMIT:-20}
cat > "$out/defects.cpp" <<'CPP'
#include <cmath>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <vector>
#include "chrono/core/ChRotation.h"
#include "chrono/utils/ChConstants.h"
#include "chrono/utils/ChFilters.h"
#include "chrono/utils/ChUtils.h"
#include "chrono_models/vehicle/sedan/Sedan.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/driver/ChPathFollowerDriver.h"
#include "chrono_vehicle/utils/ChAdaptiveSpeedController.h"
#include "chrono_vehicle/utils/ChSteeringController.h"
#include "control-pp-doc.h"

using namespace chrono;
using namespace chrono::vehicle;

static std::ofstream csv;

static std::shared_ptr<ChBezierCurve> Axis() {
    std::vector<ChVector3d> knots{{-100, 0, 0}, {0, 0, 0}, {100, 0, 0}, {200, 0, 0}};
    std::vector<ChVector3d> in, out;
    for (auto p : knots) {
        in.push_back(p - ChVector3d(100. / 3, 0, 0));
        out.push_back(p + ChVector3d(100. / 3, 0, 0));
    }
    return std::make_shared<ChBezierCurve>(knots, in, out);
}

static std::shared_ptr<ChBezierCurve> Dlc() {
    std::vector<ChVector3d> knots{{-30, 0, 0}, {15, 0, .1}, {45, 4.825, .1}, {70, 4.825, .1}, {95, .2, .1}, {210, .2, .1}};
    std::vector<ChVector3d> in, out;
    for (auto p : knots) {
        in.push_back(p - ChVector3d(25. / 3, 0, 0));
        out.push_back(p + ChVector3d(25. / 3, 0, 0));
    }
    return std::make_shared<ChBezierCurve>(knots, in, out);
}

static ChFrameMoving<> Pose(double x, double y, double yaw, double speed, double slip = 0) {
    ChFrameMoving<> f(ChVector3d(x, y, 0), QuatFromAngleZ(yaw));
    f.SetPosDt(ChVector3d(speed * std::cos(yaw + slip), speed * std::sin(yaw + slip), 0));
    return f;
}

int main(int argc, char** argv) {
    if (argc < 3) throw std::runtime_error("usage: defects CSV DATA_ROOT | defects loop");
    if (std::strcmp(argv[1], "loop") == 0) {
        // Closed square path of side 100 m. The preview point (1000, 1000) lies beyond every segment.
        std::vector<ChVector3d> square{{0, 0, 0}, {100, 0, 0}, {100, 100, 0}, {0, 100, 0}};
        auto path = std::make_shared<ChBezierCurve>(square, true);
        ChPathSteeringControllerSR c(path, true, .5, 3.);
        c.SetGains(.1, 0);
        c.SetPreviewTime(.5);
        ChFrameMoving<> f = Pose(999, 1000, 0, 0);
        c.Reset(f);
        c.Advance(f, 0, .1);
        return 0;
    }
    csv.open(argv[1]);
    csv << std::setprecision(17);
    const std::string data = argv[2];
    SetChronoDataPath(data + "/");
    SetVehicleDataPath(data + "/vehicle/");

    // 1. Pure pursuit: the compiled controller aims at the world origin and passes an area to sin.
    {
        const double L = 2.8, dmax = .5, preview = 4;
        const double cases[][3] = {{10, 3, 0}, {-20, 2, .3}, {40, -4, -.2}, {5, 8, 1.2}, {60, 1, 0}, {-8, -6, .5}};
        int k = 0;
        for (auto& c : cases) {
            auto axis = Axis();
            ChPathSteeringControllerPP real(axis, dmax, L);
            real.SetPreviewDistance(preview);
            PpDoc doc(axis, dmax, L);
            doc.SetPreviewDistance(preview);
            ChFrameMoving<> f = Pose(c[0], c[1], c[2], 5);
            real.Reset(f);
            doc.Reset(f);
            const double compiled = real.Advance(f, 0, .1);
            const double documented = doc.Advance(f, 0, .1);
            // Independent expectation: the closest point of the X axis to the sentinel, and the angle to it.
            const double sx = c[0] + preview * std::cos(c[2]), sy = c[1] + preview * std::sin(c[2]);
            const double tx = sx - c[0], ty = -c[1];  // vehicle to target
            const double alpha = std::atan2(std::cos(c[2]) * ty - std::sin(c[2]) * tx, std::cos(c[2]) * tx + std::sin(c[2]) * ty);
            double expected = std::atan(2 * L * std::sin(alpha) / (L + preview));
            expected = std::max(-dmax, std::min(dmax, expected)) / dmax;
            const double area = (preview * std::cos(c[2])) * (0 - c[1]) - (preview * std::sin(c[2])) * (0 - c[0]);
            csv << 1 << ',' << k++ << ',' << c[0] << ',' << c[1] << ',' << c[2] << ',' << compiled << ',' << documented << ',' << expected << ','
                << area << ',' << alpha << ',' << sx << '\n';
            if (real.GetTargetLocation().Length() != 0) throw std::runtime_error("compiled target is not the origin");
            (void)sy;
        }
    }

    // 2. ChPathFollowerDriverSR: (maxWheelTurnAngle, axle_space) land in (isClosedPath, max_wheel_turn_angle).
    // 3. SR OnReset clears the gains.
    {
        sedan::Sedan sedan;
        sedan.SetContactMethod(ChContactMethod::SMC);
        sedan.SetChassisCollisionType(CollisionType::NONE);
        sedan.SetChassisFixed(true);
        sedan.SetInitPosition(ChCoordsys<>(ChVector3d(0, 0, 1), QuatFromAngleZ(0)));
        sedan.SetTireType(TireModelType::TMEASY);
        sedan.Initialize();
        ChWheeledVehicle& veh = sedan.GetVehicle();
        auto dlc = Dlc();
        ChPathFollowerDriverSR real(veh, dlc, "dlc", 8, .5, 3.0, 0, 0);
        struct Doc : public ChClosedLoopDriver {
            Doc(ChVehicle& v, std::shared_ptr<ChBezierCurve> path) : ChClosedLoopDriver(v, "path", 8, 0, 0) {
                m_speed_controller = chrono_types::make_unique<ChSpeedControllerPID>();
                m_steering_controller = chrono_types::make_unique<ChPathSteeringControllerSR>(path, false, .5, 3.0);
                Reset();
            }
            ChPathSteeringControllerSR& Sr() { return static_cast<ChPathSteeringControllerSR&>(*m_steering_controller); }
        } doc(veh, dlc);
        auto place = [&](const ChFrameMoving<>& f) {
            auto body = veh.GetChassisBody();
            body->SetFrameRefToAbs(ChFramed(f.GetPos(), f.GetRot()));
            body->SetPosDt(f.GetPosDt());
            body->SetAngVelParent(ChVector3d(0, 0, 0));
            body->Update(0, UpdateFlags::UPDATE_ALL);
        };
        ChFrameMoving<> f0 = Pose(-15, 1.2, .1, 7);
        place(f0);
        real.Reset();
        doc.Reset();
        real.GetSteeringController().SetGains(.05, 2);
        doc.Sr().SetGains(.05, 2);
        for (int k = 0; k < 8; k++) {
            ChFrameMoving<> f = Pose(-15 + 2.5 * k, 1.2 - .1 * k, .1 - .02 * k, 7);
            place(f);
            real.Advance(.125);
            doc.Advance(.125);
            csv << 2 << ',' << k << ',' << f.GetPos().x() << ',' << f.GetPos().y() << ',' << .1 - .02 * k << ',' << 7 << ',' << real.GetSteering() << ','
                << doc.GetSteering() << '\n';
        }
        // Gains set before Reset against gains set after Reset.
        ChPathSteeringControllerSR before(dlc, false, .5, 3.0), after(dlc, false, .5, 3.0);
        before.SetGains(.05, 2);
        before.Reset(f0);
        after.Reset(f0);
        after.SetGains(.05, 2);
        for (int k = 0; k < 8; k++) {
            ChFrameMoving<> f = Pose(-15 + 2.5 * k, 1.2 - .1 * k, .1 - .02 * k, 7);
            csv << 3 << ',' << k << ',' << f.GetPos().x() << ',' << f.GetPos().y() << ',' << .1 - .02 * k << ',' << 7 << ',' << before.Advance(f, 0, .125) << ','
                << after.Advance(f, 0, .125) << '\n';
        }
    }

    // 5. XT heading error: the compiled controller tests the length of a normalised velocity.
    {
        auto axis = Axis();
        auto run = [&](double speed, double slip) {
            ChPathSteeringControllerXT c(axis, .45);
            c.SetLookAheadDistance(3);
            c.SetGains(.4, 0, 1, 0);  // heading channel only
            ChFrameMoving<> f = Pose(0, 1, .5, speed, slip);
            c.Reset(f);
            return c.Advance(f, 0, .1);
        };
        // The first output of the heading filter is a constant multiple of the heading error: calibrate it
        // on a case without the defect (speed well above 1 m/s, velocity along the chassis).
        const double calibration = run(4, 0) / std::asin(-std::sin(.5));
        const double speeds[] = {0, .3, .9, 1.2, 4};
        int k = 0;
        for (double s : speeds) {
            const double slip = .3;
            const double heading = s < 1 ? .5 : .5 + slip;  // documented: below 1 m/s the chassis heading
            const double expected = calibration * std::asin(-std::sin(heading));
            csv << 5 << ',' << k++ << ',' << s << ',' << run(s, slip) << ',' << expected << '\n';
        }
    }

    // 6. Stanley: the 30 s timer clears the last error and not the integral.
    {
        auto axis = Axis();
        const double ki = .01, dmax = .5, step = 1;
        ChPathSteeringControllerStanley c(axis, dmax);
        c.SetLookAheadDistance(5);
        c.SetGains(0, ki, 0);
        utils::ChFilterPT1 delay(step, .4);
        double erri = 0, last = 0, timer = 30;
        ChFrameMoving<> f0 = Pose(-50, 1, 0, 2);
        c.Reset(f0);
        for (int k = 0; k < 40; k++) {
            ChFrameMoving<> f = Pose(-50 + 2. * k, 1, 0, 2);
            const double compiled = c.Advance(f, k * step, step);
            // Model of the header: the error is -1 m (target below a sentinel that is above the path).
            const double err = -1;
            erri += (err + last) * step / 2;
            last = err;
            const double steer = std::max(-1., std::min(1., ki * erri / dmax));
            const double expected = delay.Filter(steer);
            timer -= step;
            if (timer <= 0) {
                timer = 30;
                erri = 0;
                last = 0;
            }
            csv << 6 << ',' << k << ',' << k * step << ',' << compiled << ',' << expected << '\n';
        }
    }

    // 7. Adaptive speed controller: distance scaling and brake test.
    {
        const double target = 12, gap_time = 3, min_distance = 2, speed = 1;
        const double distances[] = {1, 2, 3, 4, 6, 10};
        int k = 0;
        for (double d : distances) {
            ChAdaptiveSpeedController c;
            c.SetGains(1, 0, 0);
            ChFrameMoving<> f = Pose(0, 0, 0, speed);
            c.Reset(f);
            const double compiled = c.Advance(f, target, gap_time, min_distance, d, 0, .1);
            const double desired = target / gap_time;
            double expected;
            if (d <= min_distance) {
                expected = -1;
            } else {
                const double scaled = desired * (d - min_distance) / (desired - min_distance);
                expected = std::max(0., std::min(target, scaled / gap_time)) - speed;
            }
            csv << 7 << ',' << k++ << ',' << d << ',' << compiled << ',' << expected << '\n';
        }
        ChAdaptiveSpeedController c;
        c.SetGains(1, 0, 0);
        ChFrameMoving<> f = Pose(0, 0, 0, speed);
        c.Reset(f);
        // desired_gap is infinite, the scaled distance is NaN, the brake test fails and the stored error is NaN.
        const double first = c.Advance(f, target, 0, min_distance, 5, 0, .1);
        const double second = c.Advance(f, target, gap_time, min_distance, 5, 0, .1);
        csv << 8 << ',' << 0 << ',' << first << ',' << (std::isnan(second) ? 1 : 0) << '\n';
    }
}
CPP
mkdir -p "$out/chrono_vehicle"
sed '/^@CHRONO_/d' "$root/src/chrono_vehicle/ChConfigVehicle.h.in" > "$out/chrono_vehicle/ChConfigVehicle.h"
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG $abi -ffunction-sections -fdata-sections -I"$root/src" -I"$here" \
    -I"$root/src/chrono/collision/bullet" -I"$build" -I"$out" -isystem "$eigen" "$out/defects.cpp" \
    "$root/src/chrono_vehicle/ChWorldFrame.cpp" "$root/src/chrono_vehicle/ChVehicle.cpp" \
    "$root/src/chrono_models/vehicle/sedan/Sedan.cpp" -Wl,--gc-sections -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/defects"
"$out/defects" "$out/cpp.csv" "$repo/data" > "$out/log.txt"
# The closed-path loop has no end: run it under a time limit and record the exit status (124 means no return).
status=0
timeout "$limit" "$out/defects" loop x > /dev/null 2>&1 || status=$?
echo "4,0,$status,0" >> "$out/cpp.csv"
