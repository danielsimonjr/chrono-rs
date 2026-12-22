#!/usr/bin/env bash
# Usage: bash src/tests/rust/control-steering.sh BUILD OUT (shared Chrono_core and Chrono_vehicle)
# Replays the XT, SR, Stanley and pure-pursuit steering controllers and the adaptive speed controller of
# Chrono::Vehicle against synthetic motions.
# Headerless cpp.csv with 24 columns:
#   kind, run, step, reset, time, dt, position xyz, rotation wxyz, velocity xyz,
#   sentinel xyz, target xyz, controller output, second output.
# kind 1 XT, 2 SR on an open path, 3 SR on a closed path, 4 Stanley, 5 pure pursuit, 6 adaptive speed controller.
# A run of 10 or more builds the controller from a JSON file with the file constructor.
# Kind 6: the sentinel columns hold the target speed, time gap and minimum distance. The target columns hold the
# distance, the speed that the controller reports and zero.
# Kind 5 compares with a derived class that replaces the two defective lines of
# ChPathSteeringControllerPP::OnAdvance by the documented ones (tracked target, preview angle in place of the
# cross-product area). Its output is column 23. Column 24 holds the output of the compiled class for the same input.
# The inputs for the other kinds avoid the defects that the Rust port does not copy: the SR gains are set after each
# reset, the XT horizontal speed is at least 1 m/s with a rounding-safe normalisation, the closed-path XT runs stay
# clear of the last segment, and the speed controller rows keep the minimum distance at zero or above the gap.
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
# Flags of the library build, empty for the generic build. Override when the library was built with other flags.
abi=${CH_REF_ABI_FLAGS:-}
cat > "$out/control.cpp" <<'CPP'
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <vector>
#include "chrono/core/ChRotation.h"
#include "chrono/functions/ChFunctionSineStep.h"
#include "chrono/utils/ChConstants.h"
#include "chrono/utils/ChUtils.h"
#include "chrono_vehicle/ChWorldFrame.h"
#include "chrono_vehicle/utils/ChAdaptiveSpeedController.h"
#include "chrono_vehicle/utils/ChSteeringController.h"

using namespace chrono;
using namespace chrono::vehicle;

static std::ofstream csv;

static void Row(int kind, int run, int step, bool reset, double t, double dt, const ChFrameMoving<>& f, const ChVector3d& s,
                const ChVector3d& target, double out, double out2 = 0) {
    const auto q = f.GetRot();
    const auto v = f.GetPosDt();
    csv << kind << ',' << run << ',' << step << ',' << reset << ',' << t << ',' << dt << ',' << f.GetPos().x() << ',' << f.GetPos().y()
        << ',' << f.GetPos().z() << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3() << ',' << v.x() << ',' << v.y()
        << ',' << v.z() << ',' << s.x() << ',' << s.y() << ',' << s.z() << ',' << target.x() << ',' << target.y() << ',' << target.z()
        << ',' << out << ',' << out2 << '\n';
}

// Double lane change of controller-steering.sh.
static std::shared_ptr<ChBezierCurve> Dlc() {
    std::vector<ChVector3d> knots{{-30, 0, 0}, {15, 0, .1}, {45, 4.825, .1}, {70, 4.825, .1}, {95, .2, .1}, {210, .2, .1}};
    std::vector<ChVector3d> in, out;
    for (auto p : knots) {
        in.push_back(p - ChVector3d(25. / 3, 0, 0));
        out.push_back(p + ChVector3d(25. / 3, 0, 0));
    }
    return std::make_shared<ChBezierCurve>(knots, in, out);
}

// Circle of radius 30 m through 12 points, closed with the spline constructor.
static std::shared_ptr<ChBezierCurve> Circle() {
    std::vector<ChVector3d> points;
    for (int k = 0; k < 12; k++) {
        const double a = k * CH_2PI / 12;
        points.push_back(ChVector3d(30 * std::cos(a), 30 * std::sin(a), 0));
    }
    return std::make_shared<ChBezierCurve>(points, true);
}

// Synthetic motion along the double lane change. The velocity is the heading
// direction rotated by a slip angle; `speed` is in m/s.
static ChFrameMoving<> DlcPose(int i, double t, double speed, bool reverse, double lateral = 1) {
    const double x = -15 + (reverse ? 60 - i : i) * 2.5;
    const double phase = (x - 15) / 95 * CH_2PI;
    const double y = 1.65 * (1 - std::cos(phase)) + lateral * .8 * std::sin(2.5 * t);
    const double yaw = .14 * std::sin(phase) + .08 * std::cos(3 * t);
    const auto q = QuatFromAngleZ(yaw) * QuatFromAngleY(.05 * std::sin(t));
    ChFrameMoving<> f(ChVector3d(x, y, .6), q);
    const double slip = .1 * std::sin(1.7 * t);
    f.SetPosDt(ChVector3d(speed * std::cos(yaw + slip), speed * std::sin(yaw + slip), .05 * std::cos(t)));
    return f;
}

// Motion on the circle: `a` is the polar angle, `clockwise` reverses the direction of travel.
static ChFrameMoving<> CirclePose(double a, double t, double speed, bool clockwise) {
    const double r = 30 + 1.2 * std::sin(3 * a);
    const double yaw = a + (clockwise ? -CH_PI_2 : CH_PI_2) + .1 * std::sin(2 * a) + .05 * std::cos(3 * t);
    ChFrameMoving<> f(ChVector3d(r * std::cos(a), r * std::sin(a), 0), QuatFromAngleZ(yaw) * QuatFromAngleX(.03 * std::sin(t)));
    const double slip = .08 * std::sin(1.3 * t);
    f.SetPosDt(ChVector3d(speed * std::cos(yaw + slip), speed * std::sin(yaw + slip), 0));
    return f;
}

// The compiled XT test `|normalised horizontal velocity| < 1` is a rounding test. Scale the velocity
// by a few ulp until the compiled test and the documented 1 m/s rule choose the same branch.
static ChFrameMoving<> RoundingSafe(ChFrameMoving<> f) {
    const ChVector3d v = f.GetPosDt();
    for (int k = 0; k < 200; k++) {
        const double scale = 1 + k * 1e-6;
        ChVector3d h(v.x() * scale, v.y() * scale, 0);
        const double length = h.Length();
        h.Normalize();
        if (length >= 1 && h.Length() >= 1) {
            f.SetPosDt(ChVector3d(v.x() * scale, v.y() * scale, v.z()));
            return f;
        }
    }
    throw std::runtime_error("no rounding-safe velocity");
}

#include "control-pp-doc.h"

int main(int argc, char** argv) {
    if (argc < 5) throw std::runtime_error("usage: control CSV STANLEY_JSON PP_JSON DATA_ROOT");
    csv.open(argv[1]);
    csv << std::setprecision(17);
    const std::string stanley_json = argv[2], pp_json = argv[3], data = argv[4];
    const double step = .125;
    auto dlc = Dlc();
    auto circle = Circle();

    // XT. Runs 0 and 1 on the double lane change; runs 2 and 3 on the circle, with and against the path
    // direction; run 11 reads the generic JSON file.
    for (int run : {0, 1, 2, 3, 11}) {
        std::unique_ptr<ChPathSteeringControllerXT> c;
        if (run == 11)
            c.reset(new ChPathSteeringControllerXT(data + "/vehicle/generic/driver/SteeringControllerXT.json", dlc, .4));
        else
            c.reset(new ChPathSteeringControllerXT(run >= 2 ? circle : dlc, run == 1 ? .45 : 0.0));
        if (run < 2) {
            c->SetLookAheadDistance(run == 1 ? 8 : 5);
            c->SetRearSteering(run == 1);
            if (run == 1) c->SetGains(.6, 1.5, .5, .8);
        } else if (run < 4) {
            c->SetLookAheadDistance(6);
            c->SetGains(.5, .8, 1.2, .6);
        }
        for (int i = 0; i <= 60; i++) {
            const double t = i * step;
            ChFrameMoving<> f;
            if (run >= 2 && run < 4) {
                const double a = run == 2 ? .1 + i * 5.1 / 60 : 5.2 - i * 5.1 / 60;
                f = CirclePose(a, t, 8 + .02 * i, run == 3);
            } else {
                f = DlcPose(i, t, run == 1 ? 9 : 6.5 + .03 * i, run == 1, run == 11 ? .4 : 1);
            }
            f = RoundingSafe(f);
            const bool reset = i == 0 || i == 30;
            if (reset) c->Reset(f);
            const double o = c->Advance(f, t, step);
            Row(1, run, i, reset, t, step, f, c->GetSentinelLocation(), c->GetTargetLocation(), o);
        }
    }

    // SR on the open lane change. The gains are set after every reset because
    // ChPathSteeringControllerSR::OnReset clears them. Run 11 reads the HMMWV JSON file and is not reset.
    for (int run : {0, 11}) {
        std::unique_ptr<ChPathSteeringControllerSR> c;
        if (run == 11)
            c.reset(new ChPathSteeringControllerSR(data + "/vehicle/hmmwv/SteeringControllerSR.json", dlc, false, .5, 3.0));
        else
            c.reset(new ChPathSteeringControllerSR(dlc, false, .5, 3.0));
        for (int i = 0; i <= 60; i++) {
            const double t = i * step;
            auto f = DlcPose(i, t, i < 8 ? 1.2 : 7 + .02 * i, false, run == 11 ? .3 : 1);
            const bool reset = run == 0 && (i == 0 || i == 40);
            if (reset) {
                c->Reset(f);
                c->SetGains(.05, 2);
                c->SetPreviewTime(.6);
            }
            const double o = c->Advance(f, t, step);
            Row(2, run, i, reset, t, step, f, c->GetSentinelLocation(), c->GetTargetLocation(), o);
        }
    }

    // SR on the closed circle: the vehicle goes around more than once and wraps the interval index.
    {
        ChPathSteeringControllerSR c(circle, true, .6, 2.8);
        const int n = 96;
        for (int i = 0; i <= n; i++) {
            const double t = i * step;
            const double a = i * CH_2PI / n * 1.05;
            const double r = 30 + 1.5 * std::sin(3 * a);
            ChFrameMoving<> f(ChVector3d(r * std::cos(a), r * std::sin(a), 0), QuatFromAngleZ(a + CH_PI_2 + .1 * std::sin(2 * a)));
            f.SetPosDt(ChVector3d(-9 * std::sin(a), 9 * std::cos(a), 0));
            const bool reset = i == 0;
            if (reset) {
                c.Reset(f);
                c.SetGains(.02, 1);
            }
            const double o = c.Advance(f, t, step);
            Row(3, 0, i, reset, t, step, f, c.GetSentinelLocation(), c.GetTargetLocation(), o);
        }
    }

    // Stanley. Runs 0, 1, 2 and 11 stop before the 30 s timer, which the compiled class does not use to clear the
    // integral (see the header). Run 2 resets at step 40, run 11 reads a JSON file. Run 3 has no integral gain and
    // crosses the timer with 75 steps of 0.5 s.
    for (int run : {0, 1, 2, 3, 11}) {
        std::unique_ptr<ChPathSteeringControllerStanley> c;
        if (run == 11) {
            c.reset(new ChPathSteeringControllerStanley(stanley_json, dlc, .5));
        } else {
            c.reset(new ChPathSteeringControllerStanley(dlc, .5));
            c->SetLookAheadDistance(4);
            c->SetRearSteering(run == 1);
            c->SetGains(.8, run == 3 ? 0 : .05, .2);
            if (run == 1) c->SetDeadZone(.3);
        }
        const double dt = .5;
        for (int i = 0; i <= (run == 3 ? 75 : 58); i++) {
            const double t = i * dt;
            auto f = DlcPose(i % 61, t, 5 + .02 * i, run == 1, .6);
            const bool reset = i == 0 || (run == 2 && i == 40);
            if (reset) c->Reset(f);
            const double o = c->Advance(f, t, dt);
            Row(4, run, i, reset, t, dt, f, c->GetSentinelLocation(), c->GetTargetLocation(), o);
        }
    }

    // Pure pursuit on the lane change. The speed rises from standstill through the start speed. Run 1 uses a
    // start speed of zero, run 11 reads a JSON file. Both outputs use the same input.
    for (int run : {0, 1, 11}) {
        const double maxangle = .5, base = 2.8;
        std::unique_ptr<PpDoc> doc;
        std::unique_ptr<ChPathSteeringControllerPP> real;
        if (run == 11) {
            doc.reset(new PpDoc(pp_json, dlc, maxangle, base));
            real.reset(new ChPathSteeringControllerPP(pp_json, dlc, maxangle, base));
            doc->kdd = .25;
            doc->vstart = 2.5;
        } else {
            doc.reset(new PpDoc(dlc, maxangle, base));
            real.reset(new ChPathSteeringControllerPP(dlc, maxangle, base));
            doc->SetPreviewDistance(4);
            real->SetPreviewDistance(4);
            doc->kdd = run == 0 ? .3 : .1;
            real->SetGain(doc->kdd);
            doc->vstart = run == 0 ? 3 : 0;
            real->SetStartSpeed(doc->vstart);
        }
        for (int i = 0; i <= 60; i++) {
            const double t = i * step;
            auto f = DlcPose(i, t, run == 1 ? (i % 20 < 4 ? 0 : 5 + .1 * i) : .2 * i, false, .6);
            const bool reset = i == 0 || i == 30;
            if (reset) {
                doc->Reset(f);
                real->Reset(f);
            }
            const double o = doc->Advance(f, t, step);
            const double compiled = real->Advance(f, t, step);
            if (doc->GetSentinelLocation() != real->GetSentinelLocation()) throw std::runtime_error("sentinel differs");
            Row(5, run, i, reset, t, step, f, doc->GetSentinelLocation(), doc->GetTargetLocation(), o, compiled);
        }
    }

    // Adaptive speed controller. Cases: gap 1.5 below the minimum 2 (no scaling), zero minimum distance, and a
    // distance at or below the minimum. Run 11 reads the HMMWV speed controller file.
    struct Case {
        double target, gap_time, min_distance;
    };
    const Case cases[] = {{3, 2, 2}, {12, 3, 0}, {8, 2, 0}};
    for (int run : {0, 1, 11}) {
        std::unique_ptr<ChAdaptiveSpeedController> c;
        if (run == 11) {
            c.reset(new ChAdaptiveSpeedController(data + "/vehicle/hmmwv/SpeedController.json"));
        } else {
            c.reset(new ChAdaptiveSpeedController());
            c->SetGains(.5, .25, .125);
        }
        const Case k = cases[run == 11 ? 2 : run];
        ChFrameMoving<> f0(ChVector3d(0, 0, 0), QuatFromAngleZ(0));
        f0.SetPosDt(ChVector3d(1, 0, 0));
        c->Reset(f0);
        for (int i = 0; i <= 40; i++) {
            const double t = i * .1;
            const double speed = 1 + .1 * i - (i > 25 ? .25 * (i - 25) : 0);
            ChFrameMoving<> f(ChVector3d(0, 0, 0), QuatFromAngleZ(.3 * std::sin(t)));
            f.SetPosDt(f.GetRotMat().GetAxisX() * speed + ChVector3d(0, 0, .5 * std::cos(t)));
            const double distance = i % 9 == 0 ? .5 * k.min_distance : 1 + .45 * i;
            const double o = c->Advance(f, k.target, k.gap_time, k.min_distance, distance, t, .1);
            Row(6, run, i, false, t, .1, f, ChVector3d(k.target, k.gap_time, k.min_distance), ChVector3d(distance, c->GetCurrentSpeed(), 0), o);
        }
    }
}
CPP
mkdir -p "$out/chrono_vehicle"
sed '/^@CHRONO_/d' "$root/src/chrono_vehicle/ChConfigVehicle.h.in" > "$out/chrono_vehicle/ChConfigVehicle.h"
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG $abi -ffunction-sections -fdata-sections -I"$root/src" -I"$here" \
    -I"$root/src/chrono/collision/bullet" -I"$build" -I"$out" -isystem "$eigen" "$out/control.cpp" \
    "$root/src/chrono_vehicle/utils/ChSteeringController.cpp" "$root/src/chrono_vehicle/utils/ChAdaptiveSpeedController.cpp" \
    "$root/src/chrono_vehicle/ChWorldFrame.cpp" -Wl,--gc-sections -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/control"
# The file constructors print one line each to standard output. The CSV goes to its own file.
"$out/control" "$out/cpp.csv" "$repo/rust/tests/control-stanley.json" "$repo/rust/tests/control-pp.json" "$repo/data" > "$out/log.txt"
