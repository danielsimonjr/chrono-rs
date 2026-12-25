#!/usr/bin/env bash
# Usage: bash src/tests/rust/robot-turtlebot.sh BUILD OUT (shared Chrono_core and ChronoModels_robot)
# Headerless cpp.csv from the real TurtleBot with collision disabled, tilted base pose and gravity along -z.
#   kind 0, one row per body in creation order: 0, index, mass, REF position xyz, REF rotation wxyz, COM position xyz,
#     world inertia xx yy zz xy xz yz (about the COM).
#   kind 1, one row per link: 1, index, type (0 lock, 1 revolute, 2 speed motor), body index 1, body index 2,
#     world frame of the link position xyz and rotation wxyz.
#   kind 2, one row per step of 1/512 s with a PSOR solver of 40000 sweeps: 2, step, time, left and right driven wheel
#     COM speed xyz and angular velocity xyz, chassis REF position xyz and rotation wxyz, chassis COM velocity xyz
#     and angular velocity xyz. The motor speeds change at step 24.
# The next rows come from robots with their collision meshes.
#   kind 3, one row per part: 3, index, COM position xyz after Translate, collision flag after EnableCollision(false) and
#     after EnableCollision(true).
#   kind 4, one row per body pair in contact on a floor of 20 m x 20 m x 1 m (index 26) that the wheels enter by 2.5 mm,
#     with a level robot: 4, index 1, index 2, number of contacts, smallest distance.
#   kind 5, the values of a kind 2 row after one step on that floor with contacts of the two driven wheels only: 5, sweeps
#     of the PSOR solver, time and so on. Contacts with friction converge slowly, so 2000 and 80000 sweeps differ.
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
#include <algorithm>
#include <map>
#include <sstream>
#include "chrono/core/ChRotation.h"
#include "chrono/core/ChDataPath.h"
#include "chrono/physics/ChBodyAuxRef.h"
#include "chrono/physics/ChLinkLock.h"
#include "chrono/physics/ChLinkMotorRotationSpeed.h"
#include "chrono/physics/ChBodyEasy.h"
#include "chrono/physics/ChContactContainer.h"
#include "chrono/physics/ChSystemNSC.h"
// The parts of the robot and their Translate are private.
#define private public
#define protected public
#include "chrono_models/robot/turtlebot/Turtlebot.h"
#undef private
#undef protected

using namespace chrono;

std::ostream* sink = &std::cout;
void Put(const ChVector3d& v) { *sink << ',' << v.x() << ',' << v.y() << ',' << v.z(); }
void Put(const ChQuaternion<>& q) { *sink << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3(); }

// Contacts of each body pair and their smallest distance.
struct Pairs : ChContactContainer::ReportContactCallback {
    std::map<ChContactable*, int> index;
    std::map<std::pair<int, int>, std::pair<int, double>> pairs;
    bool OnReportContact(const ChVector3d&, const ChVector3d&, const ChMatrix33<>&, double distance, double, const ChVector3d&,
                         const ChVector3d&, ChContactable* a, ChContactable* b, int) override {
        auto& entry = pairs.insert({std::minmax(index[a], index[b]), {0, 1e30}}).first->second;
        ++entry.first;
        entry.second = std::min(entry.second, distance);
        return true;
    }
};

void Floor(int sweeps) {
    ChSystemNSC sys;
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    sys.SetGravitationalAcceleration(ChVector3d(0, 0, -9.81));
    sys.SetSolverType(ChSolver::Type::PSOR);
    sys.GetSolver()->AsIterative()->SetMaxIterations(sweeps ? sweeps : 1);
    sys.GetSolver()->AsIterative()->SetTolerance(0);
    turtlebot::TurtleBot robot(&sys, ChVector3d(0, 0, -0.0025), QUNIT);
    robot.Initialize();
    auto material = chrono_types::make_shared<ChContactMaterialNSC>();  // as DefaultContactMaterial of the robot
    material->SetFriction(0.4f);
    material->SetRestitution(0);
    auto floor = chrono_types::make_shared<ChBodyEasyBox>(20, 20, 1, 1000, false, true, material);
    floor->SetPos(ChVector3d(0, 0, -0.5));
    floor->SetFixed(true);
    if (sweeps)
        for (int i = 0; i < 26; ++i)
            if (i != 4 && i != 6)
                sys.GetBodies()[i]->EnableCollision(false);
    sys.AddBody(floor);
    sys.DoStepDynamics(1.0 / 512);
    if (!sweeps) {
        auto pairs = chrono_types::make_shared<Pairs>();
        for (int i = 0; i < 27; ++i)
            pairs->index[sys.GetBodies()[i].get()] = i;
        sys.GetContactContainer()->ReportAllContacts(pairs);
        for (auto& p : pairs->pairs)
            std::cout << "4," << p.first.first << ',' << p.first.second << ',' << p.second.first << ',' << p.second.second << '\n';
        return;
    }
    auto chassis = robot.m_chassis->GetBody();
    std::cout << "5," << sweeps << ',' << sys.GetChTime();
    Put(robot.GetActiveWheelSpeed(turtlebot::LD));
    Put(robot.GetActiveWheelAngVel(turtlebot::LD));
    Put(robot.GetActiveWheelSpeed(turtlebot::RD));
    Put(robot.GetActiveWheelAngVel(turtlebot::RD));
    Put(chassis->GetFrameRefToAbs().GetPos());
    Put(chassis->GetFrameRefToAbs().GetRot());
    Put(chassis->GetPosDt());
    Put(chassis->GetAngVelParent());
    std::cout << '\n';
}

void Parts(const ChQuaternion<>& rot) {
    ChSystemNSC sys;
    turtlebot::TurtleBot robot(&sys, ChVector3d(0.125, -0.25, 0.375), rot);
    robot.Initialize();
    int i = 0;
    std::map<ChBody*, int> index;
    for (auto& b : sys.GetBodies())
        index[b.get()] = i++;
    std::map<int, std::string> rows;
    auto part = [&](auto& p) {
        const int n = index[p->GetBody().get()];
        p->Translate(ChVector3d(0.5 + n / 8., -n / 16., 0.25));
        std::ostringstream row;
        row << std::setprecision(17) << "3," << n;
        sink = &row;
        Put(p->GetBody()->GetPos());
        sink = &std::cout;
        p->EnableCollision(false);
        row << ',' << p->GetBody()->IsCollisionEnabled();
        p->EnableCollision(true);
        row << ',' << p->GetBody()->IsCollisionEnabled();
        rows[n] = row.str();
    };
    part(robot.m_chassis);
    part(robot.m_bottom_plate);
    part(robot.m_middle_plate);
    part(robot.m_top_plate);
    for (auto& p : robot.m_drive_wheels) part(p);
    for (auto& p : robot.m_passive_wheels) part(p);
    for (auto& p : robot.m_1st_level_rods) part(p);
    for (auto& p : robot.m_2nd_level_rods) part(p);
    for (auto& p : robot.m_3rd_level_rods) part(p);
    for (auto& row : rows)
        std::cout << row.second << '\n';
}

int main(int, char** argv) {
    SetChronoDataPath(std::string(argv[1]) + "/");
    std::cout << std::setprecision(17);
    ChSystemNSC sys;
    sys.SetGravitationalAcceleration(ChVector3d(0, 0, -9.81));
    sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
    sys.SetSolverType(ChSolver::Type::PSOR);
    sys.GetSolver()->AsIterative()->SetMaxIterations(40000);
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
    const double dt = 1.0 / 512;
    for (int i = 1; i <= 64; ++i) {
        if (i == 24) {
            robot.SetMotorSpeed(-2.5 * CH_PI, turtlebot::LD);
            robot.SetMotorSpeed(0.75 * CH_PI, turtlebot::RD);
        }
        sys.DoStepDynamics(dt);
        std::cout << "2," << i << ',' << sys.GetChTime();
        Put(robot.GetActiveWheelSpeed(turtlebot::LD));
        Put(robot.GetActiveWheelAngVel(turtlebot::LD));
        Put(robot.GetActiveWheelSpeed(turtlebot::RD));
        Put(robot.GetActiveWheelAngVel(turtlebot::RD));
        Put(chassis->GetFrameRefToAbs().GetPos());
        Put(chassis->GetFrameRefToAbs().GetRot());
        Put(chassis->GetPosDt());
        Put(chassis->GetAngVelParent());
        std::cout << '\n';
    }
    Parts(rot);
    Floor(0);
    Floor(2000);
    Floor(80000);
}
CPP
cd "$out"
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" -isystem "$yaml" \
    "$out/turtlebot.cpp" "$root/src/chrono_models/robot/turtlebot/Turtlebot.cpp" \
    -Wl,--gc-sections -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/turtlebot"
"$out/turtlebot" "$data" > "$out/cpp.csv"
