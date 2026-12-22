#!/usr/bin/env bash
# Usage: bash src/tests/rust/robot-robosimian.sh BUILD OUT (shared Chrono_core)
# Headerless CSV from the real RoboSimian robot (RoboSimian.cpp and ChRobotActuation.cpp compiled against Chrono_core).
#   kind 0, one row per body in creation order: 0, variant, index, mass, REF position xyz, REF rotation wxyz,
#     COM position xyz, world inertia xx yy zz xy xz yz (about the COM).
#     Variant 0: sled, SPEED wheels, tilted base pose. Variant 1: no sled, ANGLE wheels, another pose.
#   kind 1, one row per link: 1, variant, index, type (0 lock, 2 speed motor, 3 angle motor), body 1, body 2,
#     world frame 1 position xyz and rotation wxyz.
#   kind 2, masses: 2, variant, robot mass (variant 0 only, GetMass crashes without a sled, else -1), then the
#     four limb masses in LimbID order.
#   kind 3, one row per DoStepDynamics call of a fixed robot driven by the driving tables (pose 1 s, hold 0.5 s,
#     repeated cycle, STOP forced at step 700): 3, variant (2 SPEED wheels, 3 ANGLE wheels), step, time before
#     the step, phase index after the step (0 POSE, 1 HOLD, 2 START, 3 CYCLE, 4 STOP), then for each limb FR, RR,
#     RL, FL and motor joint1..joint8 the setpoint value and its derivative (GetMotorActuations).
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
yaml=${YAML_CPP_INCLUDE_DIR:-$root/src/chrono_thirdparty/yaml-cpp/include}
data=$(cygpath -m "$root/data" 2>/dev/null || echo "$root/data")
cat > "$out/robosimian.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include "chrono/core/ChDataPath.h"
#include "chrono/core/ChRotation.h"
#include "chrono/functions/ChFunctionSetpoint.h"
#include "chrono/physics/ChBodyAuxRef.h"
#include "chrono/physics/ChLinkLock.h"
#include "chrono/physics/ChLinkMotorRotationAngle.h"
#include "chrono/physics/ChLinkMotorRotationSpeed.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono_models/robot/robosimian/RoboSimian.h"

using namespace chrono;
using namespace chrono::robosimian;
using models::ChRobotActuation;

void Put(const ChVector3d& v) { std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z(); }
void Put(const ChQuaternion<>& q) { std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3(); }

int Index(ChSystem& sys, const ChBodyFrame* b) {
    const auto& bodies = sys.GetBodies();
    for (size_t i = 0; i < bodies.size(); ++i)
        if (static_cast<const ChBodyFrame*>(bodies[i].get()) == b)
            return static_cast<int>(i);
    return -1;
}

void Parts(ChSystem& sys, int variant) {
    const auto& bodies = sys.GetBodies();
    for (size_t i = 0; i < bodies.size(); ++i) {
        auto b = bodies[i];
        ChMatrix33<> R(b->GetRot());
        ChMatrix33<> W = R * b->GetInertia() * R.transpose();
        auto a = std::dynamic_pointer_cast<ChBodyAuxRef>(b);
        std::cout << "0," << variant << ',' << i << ',' << b->GetMass();
        Put(a->GetFrameRefToAbs().GetPos());
        Put(a->GetFrameRefToAbs().GetRot());
        Put(b->GetPos());
        std::cout << ',' << W(0, 0) << ',' << W(1, 1) << ',' << W(2, 2) << ',' << W(0, 1) << ',' << W(0, 2) << ','
                  << W(1, 2) << '\n';
    }
}

void Links(ChSystem& sys, int variant) {
    int n = 0;
    for (auto& l : sys.GetLinks()) {
        int type = -1;
        if (std::dynamic_pointer_cast<ChLinkLockLock>(l))
            type = 0;
        else if (std::dynamic_pointer_cast<ChLinkMotorRotationSpeed>(l))
            type = 2;
        else if (std::dynamic_pointer_cast<ChLinkMotorRotationAngle>(l))
            type = 3;
        auto link = std::dynamic_pointer_cast<ChLink>(l);
        std::cout << "1," << variant << ',' << n++ << ',' << type << ',' << Index(sys, link->GetBody1()) << ','
                  << Index(sys, link->GetBody2());
        auto f = link->GetFrame1Abs();
        Put(f.GetPos());
        Put(f.GetRot());
        std::cout << '\n';
    }
}

void Masses(RoboSimian& robot, int variant, bool has_sled) {
    std::cout << "2," << variant << ',' << (has_sled ? robot.GetMass() : -1.0);
    for (int i = 0; i < 4; ++i)
        std::cout << ',' << robot.GetLimb(static_cast<LimbID>(i))->GetMass();
    std::cout << '\n';
}

int Phase(const std::string& name) {
    const char* names[] = {"Pose", "Hold", "Start", "Cycle", "Stop"};
    for (int i = 0; i < 5; ++i)
        if (name == names[i])
            return i;
    return -1;
}

void Driven(const std::string& out, int variant, ActuationMode mode) {
    RoboSimian robot(ChContactMethod::NSC, true, true);
    robot.SetMotorActuationMode(mode);
    robot.SetOutputDirectory(out, "driver" + std::to_string(variant));
    auto driver = chrono_types::make_shared<ChRobotActuation>(32, GetChronoDataFile("robot/robosimian/actuation/driving_start.txt"),
                                                              GetChronoDataFile("robot/robosimian/actuation/driving_cycle.txt"),
                                                              GetChronoDataFile("robot/robosimian/actuation/driving_stop.txt"), true);
    driver->SetTimeOffsets(1.0, 0.5);
    robot.SetDriver(driver);
    robot.Initialize(ChCoordsys<>(ChVector3d(0, 0, 1), QUNIT));
    const double dt = 0.005;
    for (int step = 0; step < 800; ++step) {
        if (step == 700)
            driver->SetPhase(ChRobotActuation::Phase::STOP);
        double time = robot.GetSystem()->GetChTime();
        robot.DoStepDynamics(dt);
        std::cout << "3," << variant << ',' << step << ',' << time << ',' << Phase(driver->GetCurrentPhase());
        for (int i = 0; i < 4; ++i) {
            std::array<double, 8> angles, speeds;
            robot.GetLimb(static_cast<LimbID>(i))->GetMotorActuations(angles, speeds);
            for (int k = 0; k < 8; ++k)
                std::cout << ',' << angles[k] << ',' << speeds[k];
        }
        std::cout << '\n';
    }
}

int main(int, char** argv) {
    SetChronoDataPath(std::string(argv[1]) + "/");
    const std::string out = argv[2];
    std::cout << std::setprecision(17);
    {
        RoboSimian robot(ChContactMethod::NSC, true, false);
        robot.SetOutputDirectory(out, "assembly0");
        robot.Initialize(ChCoordsys<>(ChVector3d(0.25, -0.5, 0.75), QuatFromAngleZ(0.75) * QuatFromAngleX(0.125)));
        Parts(*robot.GetSystem(), 0);
        Links(*robot.GetSystem(), 0);
        Masses(robot, 0, true);
    }
    {
        RoboSimian robot(ChContactMethod::NSC, false, false);
        robot.SetMotorActuationMode(ActuationMode::ANGLE);
        robot.SetOutputDirectory(out, "assembly1");
        robot.Initialize(ChCoordsys<>(ChVector3d(-1, 2, 0.5), QuatFromAngleY(-0.25) * QuatFromAngleZ(2.5)));
        Parts(*robot.GetSystem(), 1);
        Links(*robot.GetSystem(), 1);
        Masses(robot, 1, false);
    }
    // RoboSimian::DoStepDynamics keeps the integrated wheel angles in a function-static array that every robot
    // shares, so only one ANGLE-mode robot is driven in this process.
    Driven(out, 2, ActuationMode::SPEED);
    Driven(out, 3, ActuationMode::ANGLE);
    return 0;
}
CPP
"${CXX:-$compiler}" -std=c++17 -O1 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" -isystem "$yaml" \
    "$out/robosimian.cpp" "$root/src/chrono_models/robot/robosimian/RoboSimian.cpp" "$root/src/chrono_models/robot/ChRobotActuation.cpp" \
    -Wl,--gc-sections -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/robosimian"
"$out/robosimian" "$data" "$out" > "$out/robot-robosimian.csv"
