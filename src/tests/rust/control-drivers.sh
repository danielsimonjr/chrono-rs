#!/usr/bin/env bash
# Usage: bash src/tests/rust/control-drivers.sh BUILD OUT (shared Chrono_core, Chrono_vehicle and ChronoModels_vehicle)
# Replays the drivers of Chrono::Vehicle that combine a steering controller with a speed controller, against a real
# Sedan vehicle whose chassis the generator moves along synthetic motions (no dynamics step). Each driver reads the
# chassis reference frame, the speed and the point acceleration of the vehicle as it does in a simulation.
# Headerless cpp.csv with 40 columns:
#   0 kind, 1 run, 2 step, 3 reset, 4 time, 5 dt,
#   6-8 reference position, 9-12 reference rotation wxyz, 13-15 reference velocity, 16-18 reference acceleration (world),
#   19 vehicle speed, 20 lateral acceleration (chassis y of GetPointAcceleration), 21-24 kind-specific inputs,
#   25 steering, 26 throttle, 27 braking, 28-30 sentinel, 31-33 target, 34 kind-specific output,
#   35-39 human driver statistics: average speed, maximum speed, minimum speed, maximum and minimum lateral acceleration.
# kind 7 ChPathFollowerACCDriver (inputs: target speed, time gap, minimum distance, distance; run 11 reads JSON files),
# kind 8 closed-loop path followers (inputs: target speed, wheel base, maximum steering angle, zero duration;
#   output 34 holds the ramp duration): run 0 PID, 1 XT, 3 Stanley (the compiled driver classes), 2 SR and 4 pure pursuit
#   (ChClosedLoopDriver with the controller built with the documented arguments, see below),
# kind 9 AIDriver (inputs: longitudinal acceleration, front and rear angle; output 34: the driver target speed; run 11
#   reads the Sedan JSON file),
# kind 10 ChHumanDriver (output 34: traveled distance; run 11 reads HumanController.json).
# ChPathFollowerDriverSR passes (maxWheelTurnAngle, axle_space) as (isClosedPath, max_wheel_turn_angle), and
# ChPathFollowerDriverPP uses the pure-pursuit controller that never tracks its target. Run 2 and run 4 therefore
# derive from ChClosedLoopDriver, the class that holds the shared Advance, and install the controller that the
# constructor was meant to build (control-pp-doc.h for pure pursuit).
# The XT rows use a velocity scaled by a few ulp so that the compiled rounding test of ChPathSteeringControllerXT agrees
# with the documented 1 m/s rule (see control-steering.sh).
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
limit=${CH_REF_TIMEOUT:-600}
cat > "$out/drivers.cpp" <<'CPP'
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <vector>
#include "chrono/core/ChRotation.h"
#include "chrono/utils/ChConstants.h"
#include "chrono/utils/ChUtils.h"
#include "chrono_models/vehicle/sedan/Sedan.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/driver/ChAIDriver.h"
#include "chrono_vehicle/driver/ChHumanDriver.h"
#include "chrono_vehicle/driver/ChPathFollowerACCDriver.h"
#include "chrono_vehicle/driver/ChPathFollowerDriver.h"
#include "chrono_vehicle/driver/AIDriver.h"
#include "chrono_vehicle/utils/ChSpeedController.h"
#include "control-pp-doc.h"

using namespace chrono;
using namespace chrono::vehicle;

static std::ofstream csv;

struct Inputs {
    double e[4] = {0, 0, 0, 0};
};
struct Outputs {
    double steering = 0, throttle = 0, braking = 0, extra = 0;
    ChVector3d sentinel, target;
    double stats[5] = {0, 0, 0, 0, 0};
};

// Put the chassis reference frame on a synthetic state and set the clock. The driver sees these numbers.
static void Place(ChVehicle& v, double t, const ChFrameMoving<>& f, const ChVector3d& acc) {
    auto body = v.GetChassisBody();
    body->SetFrameRefToAbs(ChFramed(f.GetPos(), f.GetRot()));
    body->SetPosDt(f.GetPosDt());
    body->SetAngVelParent(ChVector3d(0, 0, 0));
    body->SetPosDt2(acc);
    v.GetSystem()->SetChTime(t);
    body->Update(t, UpdateFlags::UPDATE_ALL);
}

static void Row(int kind, int run, int step, bool reset, double t, double dt, ChVehicle& v, const Inputs& in, const Outputs& o) {
    const ChFrameMoving<>& f = v.GetRefFrame();
    const auto q = f.GetRot();
    const auto vel = f.GetPosDt();
    const auto acc = f.PointAccelerationLocalToParent(ChVector3d(0, 0, 0));
    csv << kind << ',' << run << ',' << step << ',' << reset << ',' << t << ',' << dt << ',' << f.GetPos().x() << ',' << f.GetPos().y()
        << ',' << f.GetPos().z() << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3() << ',' << vel.x() << ',' << vel.y()
        << ',' << vel.z() << ',' << acc.x() << ',' << acc.y() << ',' << acc.z() << ',' << v.GetSpeed() << ','
        << v.GetPointAcceleration(ChVector3d(0, 0, 0)).y();
    for (double x : in.e) csv << ',' << x;
    csv << ',' << o.steering << ',' << o.throttle << ',' << o.braking << ',' << o.sentinel.x() << ',' << o.sentinel.y() << ','
        << o.sentinel.z() << ',' << o.target.x() << ',' << o.target.y() << ',' << o.target.z() << ',' << o.extra;
    for (double x : o.stats) csv << ',' << x;
    csv << '\n';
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

static std::shared_ptr<ChBezierCurve> Circle() {
    std::vector<ChVector3d> points;
    for (int k = 0; k < 12; k++) {
        const double a = k * CH_2PI / 12;
        points.push_back(ChVector3d(30 * std::cos(a), 30 * std::sin(a), 0));
    }
    return std::make_shared<ChBezierCurve>(points, true);
}

// Motion along the double lane change; the velocity is the heading rotated by a slip angle.
static ChFrameMoving<> DlcPose(int i, double t, double speed, double lateral = 1) {
    const double x = -15 + i * 2.5;
    const double phase = (x - 15) / 95 * CH_2PI;
    const double y = 1.65 * (1 - std::cos(phase)) + lateral * .8 * std::sin(2.5 * t);
    const double yaw = .14 * std::sin(phase) + .08 * std::cos(3 * t);
    const auto q = QuatFromAngleZ(yaw) * QuatFromAngleY(.05 * std::sin(t));
    ChFrameMoving<> f(ChVector3d(x, y, .6), q);
    const double slip = .1 * std::sin(1.7 * t);
    f.SetPosDt(ChVector3d(speed * std::cos(yaw + slip), speed * std::sin(yaw + slip), .05 * std::cos(t)));
    return f;
}

static ChFrameMoving<> CirclePose(double a, double t, double speed) {
    const double r = 30 + 1.2 * std::sin(3 * a);
    const double yaw = a + CH_PI_2 + .1 * std::sin(2 * a) + .05 * std::cos(3 * t);
    ChFrameMoving<> f(ChVector3d(r * std::cos(a), r * std::sin(a), .6), QuatFromAngleZ(yaw) * QuatFromAngleX(.03 * std::sin(t)));
    const double slip = .08 * std::sin(1.3 * t);
    f.SetPosDt(ChVector3d(speed * std::cos(yaw + slip), speed * std::sin(yaw + slip), 0));
    return f;
}

// The compiled XT test `|normalised horizontal velocity| < 1` is a rounding test. Scale the velocity by a few ulp
// until the compiled test and the documented 1 m/s rule choose the same branch.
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

static ChVector3d Accel(double t) { return ChVector3d(.5 * std::sin(t), 3 * std::cos(1.3 * t), .1); }

// ChClosedLoopDriver with the controller that its derived constructor meant to build.
struct Loop : public ChClosedLoopDriver {
    Loop(ChVehicle& v, std::unique_ptr<ChSteeringController> steering, double target, double zero, double ramp)
        : ChClosedLoopDriver(v, "path", target, zero, ramp) {
        m_speed_controller = chrono_types::make_unique<ChSpeedControllerPID>();
        m_steering_controller = std::move(steering);
        Reset();
    }
    ChSteeringController& Steering() { return *m_steering_controller; }
    ChSpeedControllerPID& Speed() { return static_cast<ChSpeedControllerPID&>(*m_speed_controller); }
};

struct Ai : public AIDriver {
    using AIDriver::AIDriver;
    double Target() const { return m_target_speed; }
};

int main(int argc, char** argv) {
    if (argc < 3) throw std::runtime_error("usage: drivers CSV DATA_ROOT");
    csv.open(argv[1]);
    csv << std::setprecision(17);
    const std::string data = argv[2];
    SetChronoDataPath(data + "/");
    SetVehicleDataPath(data + "/vehicle/");

    sedan::Sedan sedan;
    sedan.SetContactMethod(ChContactMethod::SMC);
    sedan.SetChassisCollisionType(CollisionType::NONE);
    sedan.SetChassisFixed(true);
    sedan.SetInitPosition(ChCoordsys<>(ChVector3d(0, 0, 1), QuatFromAngleZ(0)));
    sedan.SetTireType(TireModelType::TMEASY);
    sedan.Initialize();
    ChWheeledVehicle& veh = sedan.GetVehicle();
    const double wheelbase = veh.GetWheelbase();
    const double maxangle = veh.GetMaxSteeringAngle();
    auto dlc = Dlc();
    auto circle = Circle();
    const double dt = .125;

    // Adaptive cruise driver: PID steering and the adaptive speed controller.
    struct Cruise {
        double target, gap, min;
    };
    const Cruise cruise[] = {{3, 2, 2}, {12, 3, 0}, {8, 2, 0}};
    for (int run : {0, 1, 11}) {
        const Cruise k = cruise[run == 11 ? 2 : run];
        std::unique_ptr<ChPathFollowerACCDriver> d;
        if (run == 11)
            d.reset(new ChPathFollowerACCDriver(veh, data + "/vehicle/hmmwv/SteeringController.json", data + "/vehicle/hmmwv/SpeedController.json", dlc,
                                                "dlc", k.target, k.gap, k.min, 10));
        else
            d.reset(new ChPathFollowerACCDriver(veh, dlc, "dlc", k.target, k.gap, k.min, 10));
        if (run != 11) {
            d->GetSteeringController().SetLookAheadDistance(5);
            d->GetSteeringController().SetGains(.5, .025, .0625);
            d->GetSpeedController().SetGains(.5, .25, .125);
        }
        for (int i = 0; i <= 60; i++) {
            const double t = i * dt;
            const double speed = 2 + 6 * std::sin(.5 * t) * std::sin(.5 * t) + (i > 40 ? -.2 * (i - 40) : 0);
            const double distance = i % 11 == 0 ? .5 * k.min : 1 + .45 * i;
            Place(veh, t, DlcPose(i, t, speed), Accel(t));
            const bool reset = i == 0 || i == 30;
            if (reset) d->Reset();
            d->SetCurrentDistance(distance);
            d->Advance(dt);
            Inputs in{{k.target, k.gap, k.min, distance}};
            Outputs o;
            o.steering = d->GetSteering();
            o.throttle = d->GetThrottle();
            o.braking = d->GetBraking();
            o.sentinel = d->GetSteeringController().GetSentinelLocation();
            o.target = d->GetSteeringController().GetTargetLocation();
            Row(7, run, i, reset, t, dt, veh, in, o);
        }
    }

    // Closed-loop path followers. Zero duration 0.25 s, ramp 1 s, target speed 8 m/s.
    const double zero = .25, ramp = 1, target = 8;
    for (int run : {0, 1, 2, 3, 4}) {
        std::unique_ptr<ChClosedLoopDriver> d;
        ChSteeringController* steer = nullptr;
        ChSpeedControllerPID* pid = nullptr;
        std::unique_ptr<ChPathSteeringControllerSR> sr;
        if (run == 0) {
            auto c = new ChPathFollowerDriver(veh, dlc, "dlc", target, zero, ramp);
            c->GetSteeringController().SetGains(.5, .025, .0625);
            c->GetSteeringController().SetLookAheadDistance(5);
            c->GetSpeedController().SetGains(.4, .125, .03125);
            d.reset(c);
            steer = &c->GetSteeringController();
            pid = &c->GetSpeedController();
        } else if (run == 1) {
            auto c = new ChPathFollowerDriverXT(veh, dlc, "dlc", target, .45, zero, ramp);
            c->GetSteeringController().SetLookAheadDistance(6);
            c->GetSteeringController().SetGains(.5, .8, 1.2, .6);
            c->GetSpeedController().SetGains(.4, .125, .03125);
            d.reset(c);
            steer = &c->GetSteeringController();
            pid = &c->GetSpeedController();
        } else if (run == 3) {
            auto c = new ChPathFollowerDriverStanley(veh, dlc, "dlc", target, .5, zero, ramp);
            c->GetSteeringController().SetLookAheadDistance(4);
            c->GetSteeringController().SetGains(.8, .05, .2);
            c->GetSpeedController().SetGains(.4, .125, .03125);
            d.reset(c);
            steer = &c->GetSteeringController();
            pid = &c->GetSpeedController();
        } else if (run == 2) {
            auto c = new Loop(veh, std::unique_ptr<ChSteeringController>(new ChPathSteeringControllerSR(dlc, false, .5, 3.0)), target, zero, ramp);
            c->Speed().SetGains(.4, .125, .03125);
            d.reset(c);
            steer = &c->Steering();
            pid = &c->Speed();
        } else {
            auto pp = new PpDoc(dlc, maxangle, wheelbase);
            pp->SetPreviewDistance(4);
            pp->kdd = .2;
            pp->vstart = 3;
            auto c = new Loop(veh, std::unique_ptr<ChSteeringController>(pp), target, zero, ramp);
            c->Speed().SetGains(.4, .125, .03125);
            d.reset(c);
            steer = &c->Steering();
            pid = &c->Speed();
        }
        for (int i = 0; i <= 60; i++) {
            const double t = i * dt;
            const double speed = 3 + 7 * std::sin(.7 * t) * std::sin(.7 * t);
            Place(veh, t, run == 1 ? RoundingSafe(DlcPose(i, t, speed, .7)) : DlcPose(i, t, speed, .7), Accel(t));
            const bool reset = i == 0 || i == 30;
            if (reset) {
                d->Reset();
                if (run == 2) {
                    auto& sr = static_cast<ChPathSteeringControllerSR&>(*steer);
                    // ChPathSteeringControllerSR::OnReset clears the gains.
                    sr.SetGains(.05, 2);
                    sr.SetPreviewTime(.6);
                }
            }
            d->Advance(dt);
            Inputs in{{target, wheelbase, maxangle, zero}};
            Outputs o;
            o.steering = d->GetSteering();
            o.throttle = d->GetThrottle();
            o.braking = d->GetBraking();
            o.sentinel = steer->GetSentinelLocation();
            o.target = steer->GetTargetLocation();
            o.extra = ramp;
            Row(8, run, i, reset, t, dt, veh, in, o);
        }
        (void)pid;
    }

    // AI driver. Time repeats at step 20 and goes back at step 35.
    for (int run : {0, 11}) {
        std::unique_ptr<Ai> d;
        if (run == 11) {
            d.reset(new Ai(veh, data + "/vehicle/sedan/driver/Sedan_AIDriver.json"));
        } else {
            d.reset(new Ai(veh, data + "/vehicle/sedan/driver/Sedan_AIDriver.json"));
            d->SetSpeedControllerGains(.5, .25, .125);
            d->SetThresholdThrottle(.35);
        }
        for (int i = 0; i <= 60; i++) {
            const double clock = i * dt;
            const double sync_time = i == 20 ? 19 * dt : i == 35 ? .5 : i * dt;
            const double acc = 1.5 * std::sin(.6 * clock) - (i > 45 ? 2 : 0);
            const double front = .5 * std::sin(.9 * clock);
            const double rear = .1 * std::cos(clock);
            const double speed = 2 + 4 * std::sin(.4 * clock) * std::sin(.4 * clock);
            Place(veh, clock, DlcPose(i, clock, speed), Accel(clock));
            const bool reset = i == 25;
            if (reset) d->GetSpeedController().Reset(veh.GetRefFrame());
            d->Synchronize(sync_time, acc, front, rear);
            d->Advance(dt);
            Inputs in{{acc, front, rear, sync_time}};
            Outputs o;
            o.steering = d->GetSteering();
            o.throttle = d->GetThrottle();
            o.braking = d->GetBraking();
            o.extra = d->Target();
            Row(9, run, i, reset, clock, dt, veh, in, o);
        }
    }

    // Human driver on the open lane change, on the circle (closed) and with the HMMWV JSON file.
    for (int run : {0, 1, 11}) {
        const bool closed = run == 1;
        std::unique_ptr<ChHumanDriver> d;
        if (run == 11)
            d.reset(new ChHumanDriver(data + "/vehicle/hmmwv/driver/HumanController.json", veh, dlc, "dlc", 5, .6, 3.0));
        else
            d.reset(new ChHumanDriver(veh, closed ? circle : dlc, "path", 5, .6, 3.0));
        d->Initialize();
        if (run == 0) {
            d->SetPreviewTime(.6);
            d->SetLateralGains(.15, 1.5);
            d->SetLongitudinalGains(.12, .2, .3);
            d->SetSpeedRange(6, 20);
        }
        for (int i = 0; i <= 80; i++) {
            const double t = i * dt;
            const double speed = 1 + 11 * std::sin(.45 * t) * std::sin(.45 * t);
            ChFrameMoving<> f;
            if (closed)
                f = CirclePose(.05 + i * .06, t, speed);
            else
                f = DlcPose(i * 3 / 4, t, speed, .5);
            Place(veh, t, f, Accel(t));
            d->Advance(dt);
            Inputs in{{0, 0, 0, 0}};
            Outputs o;
            o.steering = d->GetSteering();
            o.throttle = d->GetThrottle();
            o.braking = d->GetBraking();
            o.sentinel = d->GetSentinelLocation();
            o.target = d->GetTargetLocation();
            o.extra = d->GetTraveledDistance();
            o.stats[0] = d->GetAverageSpeed();
            o.stats[1] = d->GetMaxSpeed();
            o.stats[2] = d->GetMinSpeed();
            o.stats[3] = d->GetMaxLatAcc();
            o.stats[4] = d->GetMinLatAcc();
            Row(10, run, i, false, t, dt, veh, in, o);
        }
    }
}
CPP
mkdir -p "$out/chrono_vehicle"
sed '/^@CHRONO_/d' "$root/src/chrono_vehicle/ChConfigVehicle.h.in" > "$out/chrono_vehicle/ChConfigVehicle.h"
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG $abi -ffunction-sections -fdata-sections -I"$root/src" -I"$here" \
    -I"$root/src/chrono/collision/bullet" -I"$build" -I"$out" -isystem "$eigen" "$out/drivers.cpp" \
    "$root/src/chrono_vehicle/ChWorldFrame.cpp" "$root/src/chrono_vehicle/ChVehicle.cpp" \
    "$root/src/chrono_models/vehicle/sedan/Sedan.cpp" -Wl,--gc-sections -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/drivers"
# A closed course can make the human driver search loop for ever: bound the run.
timeout "$limit" "$out/drivers" "$out/cpp.csv" "$repo/data" > "$out/log.txt"
