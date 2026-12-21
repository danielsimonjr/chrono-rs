#!/usr/bin/env bash
# Usage: bash src/tests/rust/controller-loop.sh BUILD OUT (shared Chrono_core)
# CSV: rear, step, reset, time, dt, position XYZ, rotation WXYZ, speed error,
# sentinel XYZ, target XYZ, signed error, raw/clipped steering, raw/clipped
# speed PID, segment in original knot order.
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/controller-loop.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/steering.cpp" <<'CPP'
#include <algorithm>
#include <stdexcept>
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


static std::shared_ptr<ChBezierCurve> Curve(int start) {
    const ChVector3d knot[4] = {{12,0,0}, {0,9,.75}, {-12,0,0}, {0,-9,-.75}};
    const ChVector3d arm[4] = {{0,5,.375}, {-6,0,0}, {0,-5,-.375}, {6,0,0}};
    std::vector<ChVector3d> points, in, out;
    for (int i=0; i<4; i++) {
        const int k = (i+start)%4;
        points.push_back(knot[k]);
        in.push_back(knot[k]-arm[k]);
        out.push_back(knot[k]+arm[k]);
    }
    return std::make_shared<ChBezierCurve>(points, in, out, true);
}

// The tracker's current interval is private. Identify it by the unique
// matching projected target on the original four segments. Require that
// no other segment is closer to the sentinel.
static int Interval(const ChBezierCurve& path, const Steering& steering) {
    auto s = steering.GetSentinelLocation();
    auto p = steering.GetTargetLocation();
    int result = -1;
    for (int k=0; k<4; k++) {
        double u = .5;
        auto q = path.CalcClosestPoint(s, k, u);
        if ((q-p).Length2() < 1e-22) {
            if (result >= 0) throw std::runtime_error("ambiguous target");
            result = k;
        } else if ((q-s).Length2() < (p-s).Length2()) {
            throw std::runtime_error("missed closer interval");
        }
    }
    if (result < 0) throw std::runtime_error("untracked target");
    return result;
}

int main() {
    // The explicit-control constructor keeps a nearly coincident endpoint
    // verbatim. At the exact squared-distance threshold it adds a segment.
    for (double dy : {0.0005, 0.001, 0.0015}) {
        std::vector<ChVector3d> points{{0,0,0},{1,0,0},{0,1,0},{0,dy,0}};
        ChBezierCurve curve(points,points,points,true);
        if (curve.GetNumSegments() != (dy < .001 ? 3u : 4u) || curve.Eval(2,1.).y() != dy)
            throw std::runtime_error("unexpected explicit-control closure");
        // The knot-only constructor also retains the final position at exactly
        // 1 mm. That offset enters both periodic spline boundary equations.
        ChBezierCurve spline(points,true);
        if (spline.GetNumSegments() != (dy <= .001 ? 3u : 4u) || spline.Eval(2,1.).y() != dy)
            throw std::runtime_error("unexpected spline closure");
        if (dy <= .001 && (std::abs(spline.Eval(0,.5).y() - (-.25 + dy/8)) > 1e-14 ||
                           std::abs(spline.Eval(2,.5).y() - (.625 + dy/2)) > 1e-14))
            throw std::runtime_error("unexpected spline controls");
    }
    std::cout << std::setprecision(17);
    const auto path = Curve(0);
    for (int rear=0; rear<=1; rear++) {
        // Upstream ChBezierCurveTracker::CalcClosestPoint passes i+1 rather
        // than nextInterval when probing forward at the final segment.
        // Shift the forward loop's knot origin by two to keep every C++
        // access in bounds. Reverse directly probes the original 0 -> 3 seam.
        // Rust and Wasm both track the original order throughout.
        Steering steering(rear ? path : Curve(2));
        double distance = rear ? -2.5 : 2.5;
        steering.SetLookAheadDistance(distance);
        steering.SetRearSteering(rear);
        steering.SetGains(.65, .125, .03125);
        utils::ChControllerPID speed(.4, .125, .03125);
        double time=0;
        for (int i=0; i<=64; i++) {
            // The front loop reverses travel at step 36 without turning
            // around. The rear-steering pass reverses throughout.
            double dt = i%3==0 ? .0625 : .09375;
            double u = rear ? (.859375-i/32.) : (-.859375+(i<=36 ? i : 72-i)/16.);
            int segment = (int(std::floor(u))+4)%4;
            double t = u - std::floor(u);
            auto point = path->Eval(segment,t);
            auto tangent = path->EvalDer(segment,t);
            double yaw = std::atan2(tangent.y(),tangent.x()) + .055*std::cos(3*time);
            auto q = QuatFromAngleZ(yaw)*QuatFromAngleY(.035*std::sin(2*time));
            double offset = 1.3*std::sin(2.75*time + .25) + .175;
            auto pos = point + ChVector3d(-offset*std::sin(yaw),offset*std::cos(yaw),.4)
                       - q.Rotate(ChVector3d(distance,0,0));
            ChFrameMoving<> frame(pos,q);
            bool reset = i==0 || i==16 || i==32 || i==54;
            if (reset) {
                steering.Reset(frame);
                speed.Reset();
            }
            const double error = 3.5*std::cos(3*time) + (rear || i>36 ? -1. : 1.);
            const double raw = steering.Advance(frame,time,dt);
            const double drive = speed.GetOutput(error,time);
            std::cout << rear << ',' << i << ',' << reset << ',' << time << ',' << dt;
            Write(pos);
            std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3() << ',' << error;
            Write(steering.GetSentinelLocation());
            Write(steering.GetTargetLocation());
            std::cout << ',' << steering.Error() << ',' << raw << ',' << ChClamp(raw,-1.,1.)
                      << ',' << drive << ',' << ChClamp(drive,-1.,1.) << ',' << Interval(*path,steering) << '\n';
            time += dt;
        }
    }
}
CPP
# Link the actual vehicle PID controller without requiring other vehicle modules.
mkdir -p "$tmp/chrono_vehicle"
sed '/^@CHRONO_/d' "$root/src/chrono_vehicle/ChConfigVehicle.h.in" > "$tmp/chrono_vehicle/ChConfigVehicle.h"
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -ffunction-sections -fdata-sections -I"$root/src" \
    -I"$root/src/chrono/collision/bullet" -I"$build" -I"$tmp" -isystem "$eigen" "$tmp/steering.cpp" \
    "$root/src/chrono_vehicle/utils/ChSteeringController.cpp" "$root/src/chrono_vehicle/ChWorldFrame.cpp" \
    -Wl,--gc-sections -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/steering"
"$tmp/steering" > "$out/cpp.csv"
awk -F, 'NF != 25 { exit 1 } END { if (NR != 130) exit 1 }' "$out/cpp.csv"
