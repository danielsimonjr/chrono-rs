#!/usr/bin/env bash
# Usage: bash src/tests/rust/robot-robosimian-rig.sh BUILD OUT (shared Chrono_core)
# Headerless cpp.csv from the real RoboSimian (RoboSimian.cpp and ChRobotActuation.cpp compiled against Chrono_core). Every
# robot has the sled. Bodies count in creation order; the floor and the direct-drive wheel follow the 42 robot bodies.
#   kind 0, driven flight without collisions: 60 steps of 1 ms from (0.5, -0.25, 1.5), turned 0.5 about Z and 0.1 about Y,
#     driving tables with pose 0.25 s and hold 0.05 s, ChSolverBB with 20000 iterations. 0, step, 32 motor torques
#     (GetMotorTorques of FR, RR, RL, FL), four wheel positions (GetWheelPos), four wheel angular velocities (GetWheelAngVelocity),
#     then for each motor the part of the torque that the drift of the joint adds, frame 1 against frame 2: the moment of the
#     reaction force about the position drift and half the tilt of the axes times the reaction torque.
#   kind 1, contacts of one group of shapes with a floor box of friction 0.8, NSC: 1, variant, first body, second body,
#     number of contacts, smallest distance. The robot is at the origin turned pi about X, then in variants 1, 3, 5, 7 also
#     0.02 about X and 0.01 about Y; variant 8 has the small turns only. CollisionFlags and floor top: variants 0 and 1
#     WHEELS -1.213, 2 and 3 LIMBS -1.148, 4 and 5 SLED -0.297, 6 and 7 CHASSIS -0.118, 8 CHASSIS -0.233.
#   kind 2, default collision flags on a floor in a default ChSystemSMC: robot turned pi + 0.02 about X and 0.01 about Y,
#     10 steps of 1 ms, ChSolverBB with 20000 iterations: 2, step, chassis position, rotation, velocity, angular velocity,
#     then the position and the contact force of each wheel.
#   kind 3, ANGLE wheels in the air: wheel motor of limb FR at 100 rad/s times the time, 90 steps of 1 ms: 3, step, chassis
#     position, wheel rotation wxyz (REF), wheel motor angle.
#   kind 7, as kind 3 with -100 rad/s.
#   kind 8, as kind 3 with a setpoint that jumps by up to 1.3 pi in a step and rests for 5 steps, 40 steps.
#   kind 4, RS_WheelDD "dd" at (-0.42943, -0.19252, 0.0638), rpy (0, 1.5708, -1.5708) on the falling robot, chassis turned as in
#     kind 0 and spinning at 1 rad/s about its X axis, 20 steps of 1 ms: 4, step, mass, position and rotation wxyz (REF),
#     velocity, angular velocity.
#   kind 6, as kind 2 in a default ChSystemNSC with friction 0.5 of the sled, 0.25 of the wheels and 0.1 of the floor.
#   kind 5, the lines of Output after steps 0 and 59 of kind 0: 5, step, limb, the 41 numbers as text.
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/rig.cpp" <<'CPP'
#include <algorithm>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <sstream>
#include "chrono/core/ChDataPath.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChBodyEasy.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono_models/robot/robosimian/RoboSimian.h"

using namespace chrono;
using namespace chrono::robosimian;
using models::ChRobotActuation;

const std::string out = OUT_DIR;
const double dt = 1e-3;

void Put(const ChVector3d& v) { std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z(); }
void Put(const ChQuaternion<>& q) { std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3(); }
LimbID Limb(int i) { return static_cast<LimbID>(i); }

void Setup(ChSystem& sys) {
    sys.SetGravitationalAcceleration(ChVector3d(0, 0, -9.81));
    sys.SetSolverType(ChSolver::Type::BARZILAIBORWEIN);
    sys.GetSolver()->AsIterative()->SetMaxIterations(20000);
}

const ChCoordsys<> flight(ChVector3d(0.5, -0.25, 1.5), QuatFromAngleZ(0.5) * QuatFromAngleY(0.1));

void Flight() {
    ChSystemNSC sys;
    Setup(sys);
    RoboSimian robot(&sys, true, false);
    robot.SetOutputDirectory(out, "flight");
    const std::string data = "robot/robosimian/actuation/driving_";
    auto driver = chrono_types::make_shared<ChRobotActuation>(32, GetChronoDataFile(data + "start.txt"), GetChronoDataFile(data + "cycle.txt"),
                                                              GetChronoDataFile(data + "stop.txt"), true);
    driver->SetTimeOffsets(0.25, 0.05);
    robot.SetDriver(driver);
    robot.Initialize(flight);
    robot.EnableCollision(CollisionFlags::NONE);
    for (int step = 0; step < 60; ++step) {
        robot.DoStepDynamics(dt);
        std::cout << "0," << step;
        for (int i = 0; i < 4; ++i)
            for (double t : robot.GetMotorTorques(Limb(i)))
                std::cout << ',' << t;
        for (int i = 0; i < 4; ++i)
            Put(robot.GetWheelPos(Limb(i)));
        for (int i = 0; i < 4; ++i)
            Put(robot.GetWheelAngVelocity(Limb(i)));
        for (const auto& link : sys.GetLinks())
            if (auto motor = std::dynamic_pointer_cast<ChLinkMotorRotation>(link)) {
                auto frame = motor->GetFrame2Abs();
                auto arm = frame.TransformDirectionParentToLocal(motor->GetFrame1Abs().GetPos() - frame.GetPos());
                auto load = motor->GetReaction2();
                auto axis = frame.TransformDirectionParentToLocal(motor->GetFrame1Abs().GetRotMat().GetAxisZ());
                std::cout << ',' << arm.Cross(load.force).z() + 0.5 * VECT_Z.Cross(axis).Cross(load.torque).z();
            }
        std::cout << '\n';
        if (step == 0 || step == 59) {
            robot.Output();
            for (int i = 0; i < 4; ++i) {
                std::ifstream file(out + "/flight_limb" + std::to_string(i) + ".dat");
                std::string line, last, word;
                while (std::getline(file, line))
                    last = line;
                std::cout << "5," << step << ',' << i;
                std::istringstream words(last);
                while (words >> word)
                    std::cout << ',' << word;
                std::cout << '\n';
            }
        }
    }
}

class Pairs : public ChContactContainer::ReportContactCallback {
  public:
    std::map<std::pair<int, int>, std::pair<int, double>> pairs;
    bool OnReportContact(const ChVector3d&, const ChVector3d&, const ChMatrix33<>&, double distance, double, const ChVector3d&, const ChVector3d&,
                         ChContactable* a, ChContactable* b, int) override {
        int i = dynamic_cast<ChBody*>(a)->GetIndex(), j = dynamic_cast<ChBody*>(b)->GetIndex();
        auto& p = pairs.insert({{std::min(i, j), std::max(i, j)}, {0, 1e9}}).first->second;
        p.first++;
        p.second = std::min(p.second, distance);
        return true;
    }
};

void Floor(ChSystem& sys, double top, float friction) {
    auto mat = ChContactMaterial::DefaultMaterial(sys.GetContactMethod());
    mat->SetFriction(friction);
    auto floor = chrono_types::make_shared<ChBodyEasyBox>(20, 20, 1, 1000, false, true, mat);
    floor->SetPos(ChVector3d(0, 0, top - 0.5));
    floor->SetFixed(true);
    sys.Add(floor);
}

const ChQuaternion<> tilt = QuatFromAngleX(0.02) * QuatFromAngleY(0.01);

void Contacts(int variant, const ChQuaternion<>& rotation, int flags, double top) {
    ChSystemNSC sys;
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    RoboSimian robot(&sys, true, false);
    robot.SetOutputDirectory(out, "contacts");
    robot.Initialize(ChCoordsys<>(VNULL, rotation));
    robot.EnableCollision(flags);
    Floor(sys, top, 0.8f);
    sys.Update(0.0, UpdateFlags::UPDATE_ALL);
    sys.GetCollisionSystem()->Initialize();
    sys.ComputeCollisions();
    auto report = chrono_types::make_shared<Pairs>();
    sys.GetContactContainer()->ReportAllContacts(report);
    for (const auto& [ids, p] : report->pairs)
        std::cout << "1," << variant << ',' << ids.first << ',' << ids.second << ',' << p.first << ',' << p.second << '\n';
}

void Drop(ChSystem& sys, int kind, double top, float friction) {
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    Setup(sys);
    RoboSimian robot(&sys, true, false);
    robot.SetOutputDirectory(out, "drop");
    if (kind == 6)
        robot.SetFrictionCoefficients(0.5f, 0.25f);
    robot.Initialize(ChCoordsys<>(VNULL, QuatFromAngleX(CH_PI) * tilt));
    Floor(sys, top, friction);
    for (int step = 0; step < 10; ++step) {
        robot.DoStepDynamics(dt);
        auto c = robot.GetChassisBody();
        std::cout << kind << ',' << step;
        Put(robot.GetChassisPos());
        Put(robot.GetChassisRot());
        Put(c->GetPosDt());
        Put(c->GetAngVelParent());
        for (int i = 0; i < 4; ++i) {
            Put(robot.GetWheelPos(Limb(i)));
            Put(robot.GetWheelBody(Limb(i))->GetContactForce());
        }
        std::cout << '\n';
    }
}

double Ramp(int, double t) { return 100 * t; }
double Back(int, double t) { return -100 * t; }
double Jump(int step, double) {
    const double values[] = {0, 2.8, 0, -2.8, 1.2, -2.8, 1.5, 5};
    return values[step / 5];
}

void Turns(int kind, int steps, double (*angle)(int, double)) {
    ChSystemNSC sys;
    Setup(sys);
    RoboSimian robot(&sys, true, false);
    robot.SetOutputDirectory(out, "turns");
    robot.SetMotorActuationMode(ActuationMode::ANGLE);
    robot.Initialize(flight);
    robot.EnableCollision(CollisionFlags::NONE);
    for (int step = 0; step < steps; ++step) {
        robot.Activate(FR, "joint8", sys.GetChTime(), angle(step, sys.GetChTime()));
        robot.DoStepDynamics(dt);
        std::cout << kind << ',' << step;
        Put(robot.GetChassisPos());
        Put(robot.GetWheelBody(FR)->GetFrameRefToAbs().GetRot());
        std::cout << ',' << robot.GetWheelAngle(FR) << '\n';
    }
}

void DirectDrive() {
    ChSystemNSC sys;
    Setup(sys);
    RoboSimian robot(&sys, true, false);
    robot.SetOutputDirectory(out, "dd");
    robot.Initialize(flight);
    RS_WheelDD wheel("dd", 2, robot.GetWheelDDContactMaterial(), &sys);
    wheel.Initialize(robot.GetChassisBody(), ChVector3d(-0.42943, -0.19252, 0.06380), ChVector3d(0.00000, +1.57080, -1.57080));
    robot.EnableCollision(CollisionFlags::NONE);
    robot.GetChassisBody()->SetAngVelLocal(ChVector3d(1, 0, 0));
    auto b = wheel.GetBody();
    for (int step = 0; step < 20; ++step) {
        robot.DoStepDynamics(dt);
        std::cout << "4," << step << ',' << b->GetMass();
        Put(wheel.GetPos());
        Put(wheel.GetRot());
        Put(b->GetPosDt());
        Put(b->GetAngVelParent());
        std::cout << '\n';
    }
}

int main() {
    SetChronoDataPath(CHRONO_DATA_DIR);
    std::cout << std::setprecision(17);
    Flight();
    const ChQuaternion<> over = QuatFromAngleX(CH_PI);
    const std::pair<int, double> groups[] = {
        {CollisionFlags::WHEELS, -1.213}, {CollisionFlags::LIMBS, -1.148}, {CollisionFlags::SLED, -0.297}, {CollisionFlags::CHASSIS, -0.118}};
    int variant = 0;
    for (auto [flags, top] : groups) {
        Contacts(variant++, over, flags, top);
        Contacts(variant++, over * tilt, flags, top);
    }
    Contacts(variant, tilt, CollisionFlags::CHASSIS, -0.233);
    ChSystemSMC smooth;
    Drop(smooth, 2, -1.218, 0.6f);
    ChSystemNSC rigid;
    Drop(rigid, 6, -1.218, 0.1f);
    Turns(3, 90, Ramp);
    Turns(7, 90, Back);
    Turns(8, 40, Jump);
    DirectDrive();
}
CPP
"${CXX:-$compiler}" -std=c++17 -O1 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -DOUT_DIR="\"$out\"" -DCHRONO_DATA_DIR="\"$root/data/\"" \
    -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" -isystem "$root/src/chrono_thirdparty/yaml-cpp/include" \
    "$out/rig.cpp" "$root/src/chrono_models/robot/robosimian/RoboSimian.cpp" "$root/src/chrono_models/robot/ChRobotActuation.cpp" \
    -Wl,--gc-sections -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/rig"
"$out/rig" > "$out/cpp.csv"
