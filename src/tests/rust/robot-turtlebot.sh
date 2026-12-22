#!/usr/bin/env bash
# Usage: bash src/tests/rust/robot-turtlebot.sh BUILD OUT (shared Chrono_core and ChronoModels_robot)
# Headerless cpp.csv from the real TurtleBot with collision disabled, tilted base pose and gravity along -z.
#   kind 0, one row per body in creation order: 0, index, mass, REF position xyz, REF rotation wxyz, COM position xyz,
#     world inertia xx yy zz xy xz yz (about the COM).
#   kind 1, one row per link: 1, index, type (0 lock, 1 revolute, 2 speed motor), body index 1, body index 2,
#     world frame of the link position xyz and rotation wxyz.
#   run.csv (not a fixture), kind 2, one row per step of 1/512 s with a PSOR solver of 2000 sweeps: 2, step, time, left and right driven wheel
#     COM speed xyz and angular velocity xyz, chassis REF position xyz and rotation wxyz, chassis COM velocity xyz
#     and angular velocity xyz. The motor speeds change at step 24.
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
cat > "$out/turtlebot.cpp" <<'CPP'
#include <fstream>
#include <iomanip>
#include <iostream>
#include "chrono/core/ChRotation.h"
#include "chrono/core/ChDataPath.h"
#include "chrono/physics/ChBodyAuxRef.h"
#include "chrono/physics/ChLinkLock.h"
#include "chrono/physics/ChLinkMotorRotationSpeed.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono_models/robot/turtlebot/Turtlebot.h"

using namespace chrono;

std::ostream* sink = &std::cout;
void Put(const ChVector3d& v) { *sink << ',' << v.x() << ',' << v.y() << ',' << v.z(); }
void Put(const ChQuaternion<>& q) { *sink << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3(); }

int main(int, char** argv) {
    SetChronoDataPath(std::string(argv[1]) + "/");
    std::cout << std::setprecision(17);
    ChSystemNSC sys;
    sys.SetGravitationalAcceleration(ChVector3d(0, 0, -9.81));
    sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
    sys.SetSolverType(ChSolver::Type::PSOR);
    sys.GetSolver()->AsIterative()->SetMaxIterations(2000);
    sys.GetSolver()->AsIterative()->SetTolerance(0);
    const ChQuaternion<> rot = QuatFromAngleZ(0.5) * QuatFromAngleY(0.0625);
    turtlebot::TurtleBot robot(&sys, ChVector3d(0.125, -0.25, 0.375), rot);
    robot.Initialize();
    for (auto& b : sys.GetBodies())
        b->EnableCollision(false);

    const auto& bodies = sys.GetBodies();
    auto index = [&](const ChBodyFrame* b) {
        for (size_t i = 0; i < bodies.size(); ++i)
            if (static_cast<const ChBodyFrame*>(bodies[i].get()) == b)
                return static_cast<int>(i);
        return -1;
    };
    for (size_t i = 0; i < bodies.size(); ++i) {
        auto b = std::dynamic_pointer_cast<ChBodyAuxRef>(bodies[i]);
        ChMatrix33<> R(b->GetRot());
        ChMatrix33<> W = R * b->GetInertia() * R.transpose();
        std::cout << "0," << i << ',' << b->GetMass();
        Put(b->GetFrameRefToAbs().GetPos());
        Put(b->GetFrameRefToAbs().GetRot());
        Put(b->GetPos());
        std::cout << ',' << W(0, 0) << ',' << W(1, 1) << ',' << W(2, 2) << ',' << W(0, 1) << ',' << W(0, 2) << ',' << W(1, 2) << '\n';
    }
    int n = 0;
    for (auto& l : sys.GetLinks()) {
        int type = 0, a = -1, b = -1;
        ChCoordsys<> frame;
        if (auto lock = std::dynamic_pointer_cast<ChLinkLock>(l)) {
            type = std::dynamic_pointer_cast<ChLinkLockRevolute>(l) ? 1 : 0;
            a = index(lock->GetBody1());
            b = index(lock->GetBody2());
            frame = lock->GetMarker1()->GetAbsCoordsys();
        } else if (auto motor = std::dynamic_pointer_cast<ChLinkMotorRotationSpeed>(l)) {
            type = 2;
            auto b1 = static_cast<ChBody*>(motor->GetBody1());
            a = index(b1);
            b = index(motor->GetBody2());
            frame = (b1->GetFrameCOMToAbs() * motor->GetFrame1Rel()).GetCoordsys();
        }
        std::cout << "1," << n++ << ',' << type << ',' << a << ',' << b;
        Put(frame.pos);
        Put(frame.rot);
        std::cout << '\n';
    }
    auto chassis = std::dynamic_pointer_cast<ChBodyAuxRef>(bodies[0]);
    std::ofstream run("run.csv");
    run << std::setprecision(17);
    sink = &run;
    const double dt = 1.0 / 512;
    for (int i = 1; i <= 64; ++i) {
        if (i == 24) {
            robot.SetMotorSpeed(-2.5 * CH_PI, turtlebot::LD);
            robot.SetMotorSpeed(0.75 * CH_PI, turtlebot::RD);
        }
        sys.DoStepDynamics(dt);
        run << "2," << i << ',' << sys.GetChTime();
        Put(robot.GetActiveWheelSpeed(turtlebot::LD));
        Put(robot.GetActiveWheelAngVel(turtlebot::LD));
        Put(robot.GetActiveWheelSpeed(turtlebot::RD));
        Put(robot.GetActiveWheelAngVel(turtlebot::RD));
        Put(chassis->GetFrameRefToAbs().GetPos());
        Put(chassis->GetFrameRefToAbs().GetRot());
        Put(chassis->GetPosDt());
        Put(chassis->GetAngVelParent());
        run << '\n';
    }
}
CPP
cd "$out"
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" -isystem "$yaml" \
    "$out/turtlebot.cpp" "$root/src/chrono_models/robot/turtlebot/Turtlebot.cpp" \
    -Wl,--gc-sections -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/turtlebot"
"$out/turtlebot" "$data" > "$out/cpp.csv"
