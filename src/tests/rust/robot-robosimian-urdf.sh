#!/usr/bin/env bash
# Usage: bash src/tests/rust/robot-robosimian-urdf.sh BUILD OUT [ITERATIONS [SHIFT]] (shared Chrono_core, liburdfdom-dev;
# URDFDOM_ROOT names a folder with its usr/include and usr/lib when it is not installed)
# Headerless cpp.csv from the real RoboSimianURDF and ChParserURDF on data/robot/robosimian/rs.urdf in a ChSystemSMC with
# Bullet collision, gravity -9.81 m/s^2 along Z and ChSolverBB with ITERATIONS iterations (default 20000), tolerance zero.
#   kind 0, one row per body after Construct (SetInitialPose((1, 2, 3)) was called before and has no effect): 0, index, fixed,
#     collision enabled, mass, center of mass, reference frame (position, rotation wxyz), world inertia xx yy zz xy xz yz.
#   kind 1, one row per link: 1, index, type (0 lock, 2 speed motor, 3 angle motor), body 1, body 2, link frame 2 (position,
#     rotation wxyz).
#   kind 2: 2, wheel radius, indices of the root, the torso, the sled and the four wheels, bounding box of the sled geometry (min,
#     max), vertices of its mesh, radius and length of the wheel geometry and the frame of its cylinder (position, rotation).
#   kind 3, functions of the 32 motors in drive mode: 3, time, 32 values after UpdateActuation(time) with a pose of 0.2 s and a
#     hold of 0.05 s. SetLocomotionPhase(STOP) precedes the last two times.
#   kind 4, SimulateToStartPose(1e-3) in drive mode with a pose of 0.2 s: 4, index, body position (COM), rotation, velocity, angular
#     velocity at the end; kind 5: 5, time, number of position and velocity states in the checkpoint file, lowest point
#     of the wheels; kind 6: 6, vector (0 position, 1 velocity), index, state of the file.
#   kind 7, a second robot after LoadCheckpoint, FixTorso(false) and a floor whose top is 0.1 mm above the lowest point of the
#     wheels, 30 steps of UpdateActuation and DoStepDynamics(1e-3): 7, step, torso position (COM), rotation, velocity, angular
#     velocity, then the position (GetWheelPos) and the contact force of each wheel. SHIFT in m (default 0) moves the floor of
#     20 m x 20 m along X and Y. That changes nothing but the rounding of the contact points, and it shows how far they decide the
#     C++ result: with 0.013, -0.021, 0.1 and 1 the rows move by up to 4.2e-5 m, 5.9e-3 m/s and 48 N in steps 0 to 17 and by up to
#     2.4e-4 m, 2.8e-2 m/s and 112 N in steps 18 to 29.
#   kind 8, a robot with a fixed root whose motor functions are zero but limb1_joint8 at 2 rad/s and limb3_joint8 at -1 rad/s,
#     after 10 steps of 1 ms: 8, motor angle (GetMotorAngle) of the four wheels, last four velocity states of its checkpoint.
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
iterations=${3:-20000}
shift=${4:-0}
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
yaml=${YAML_CPP_INCLUDE_DIR:-$root/src/chrono_thirdparty/yaml-cpp/include}
data=$(cygpath -m "$root/data" 2>/dev/null || echo "$root/data")
urdf=${URDFDOM_ROOT:-}/usr
mkdir -p "$out/chrono_parsers"
sed 's/^@CHRONO_[A-Z]*@$//' "$root/src/chrono_parsers/ChConfigParsers.h.in" > "$out/chrono_parsers/ChConfigParsers.h"
cat > "$out/urdf.cpp" <<'CPP'
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include "chrono/core/ChDataPath.h"
#include "chrono/physics/ChBodyEasy.h"
#include "chrono/physics/ChLinkMotorRotationAngle.h"
#include "chrono/physics/ChLinkMotorRotationSpeed.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/solver/ChIterativeSolverVI.h"
#include "chrono_models/robot/robosimian/RoboSimianURDF.h"

using namespace chrono;
using namespace chrono::robosimian;
using models::ChRobotActuation;

const double dt = 1e-3;
int iterations;
double shift;
std::string out;

void Put(double x) { std::cout << ',' << x; }
void Put(const ChVector3d& v) { std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z(); }
void Put(const ChQuaternion<>& q) { std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3(); }
void Motion(const ChBody& b) {
    Put(b.GetPos());
    Put(b.GetRot());
    Put(b.GetPosDt());
    Put(b.GetAngVelParent());
}

void Setup(ChSystem& sys) {
    sys.SetGravitationalAcceleration(ChVector3d(0, 0, -9.81));
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    sys.SetSolverType(ChSolver::Type::BARZILAIBORWEIN);
    sys.GetSolver()->AsIterative()->SetMaxIterations(iterations);
    sys.GetSolver()->AsIterative()->SetTolerance(0);
}

void Prepare(RoboSimianURDF& robot, LocomotionMode mode) {
    robot.SetOutputDirectory(out);
    robot.SetLocomotionMode(mode);
    robot.SetDurationStartPose(0.2);
    robot.SetDurationHold(0.05);
}

void Model() {
    ChSystemSMC sys;
    Setup(sys);
    RoboSimianURDF robot;
    Prepare(robot, LocomotionMode::DRIVE);
    robot.SetInitialPose(ChFramed(ChVector3d(1, 2, 3), QUNIT));
    robot.Construct(sys);
    std::map<const void*, int> index;
    int i = 0;
    for (const auto& b : sys.GetBodies()) {
        index[b.get()] = i;
        std::cout << "0," << i++ << ',' << b->IsFixed() << ',' << b->IsCollisionEnabled();
        Put(b->GetMass());
        Put(b->GetPos());
        auto aux = std::dynamic_pointer_cast<ChBodyAuxRef>(b);
        Put(aux->GetFrameRefToAbs().GetPos());
        Put(aux->GetFrameRefToAbs().GetRot());
        ChMatrix33<> A = b->GetRotMat() * b->GetInertia() * b->GetRotMat().transpose();
        for (double x : {A(0, 0), A(1, 1), A(2, 2), A(0, 1), A(0, 2), A(1, 2)})
            Put(x);
        std::cout << '\n';
    }
    i = 0;
    for (const auto& l : sys.GetLinks()) {
        auto link = std::dynamic_pointer_cast<ChLink>(l);
        int type = std::dynamic_pointer_cast<ChLinkMotorRotationSpeed>(l) ? 2 : std::dynamic_pointer_cast<ChLinkMotorRotationAngle>(l) ? 3 : 0;
        std::cout << "1," << i++ << ',' << type << ',' << index[static_cast<ChBody*>(link->GetBody1())] << ','
                  << index[static_cast<ChBody*>(link->GetBody2())];
        Put(link->GetFrame2Abs().GetPos());
        Put(link->GetFrame2Abs().GetRot());
        std::cout << '\n';
    }
    std::cout << "2";
    Put(robot.GetWheelRadius());
    std::cout << ',' << index[robot.GetURDF().GetRootChBody().get()] << ',' << index[robot.GetTorsoBody().get()] << ','
              << index[robot.GetSledBody().get()];
    for (const auto& w : robot.GetWheelBodies())
        std::cout << ',' << index[w.get()];
    auto box = robot.GetSledGeometry()->CalculateAABB();
    Put(box.min);
    Put(box.max);
    std::cout << ',' << robot.GetSledGeometry()->coll_meshes[0].trimesh->GetNumVertices();
    const auto& wheel = robot.GetWheelGeometry()->coll_cylinders[0];
    Put(wheel.radius);
    Put(wheel.length);
    Put(wheel.pos);
    Put(wheel.rot);
    std::cout << '\n';
}

void Actuation(LocomotionMode mode) {
    ChSystemSMC sys;
    Setup(sys);
    RoboSimianURDF robot;
    Prepare(robot, mode);
    robot.Construct(sys);
    std::vector<std::string> names;
    std::ifstream file(GetChronoDataFile("robot/robosimian/actuation/motor_names.txt"));
    for (std::string name; file >> name;)
        names.push_back(name);
    for (double t : {0.0, 0.05, 0.2, 0.225, 0.2505, 0.3, 1.5, 5.0, 9.0, 9.5}) {
        if (t == 9.0)
            robot.SetLocomotionPhase(ChRobotActuation::Phase::STOP);
        robot.UpdateActuation(t);
        std::cout << "3," << t;
        for (const auto& name : names)
            Put(robot.GetURDF().GetChMotor(name)->GetMotorFunction()->GetVal(t));
        std::cout << '\n';
    }
}

void Drive() {
    double bottom;
    {
        ChSystemSMC sys;
        Setup(sys);
        RoboSimianURDF robot;
        Prepare(robot, LocomotionMode::DRIVE);
        robot.Construct(sys);
        robot.SimulateToStartPose(dt);
        int i = 0;
        for (const auto& b : sys.GetBodies()) {
            std::cout << "4," << i++;
            Motion(*b);
            std::cout << '\n';
        }
        bottom = 1e9;
        for (int w = 0; w < 4; ++w)
            bottom = std::min(bottom, robot.GetWheelPos(w).z() - robot.GetWheelRadius());
        std::ifstream file(out + "//checkpoint." + LocomotionModeAsString(LocomotionMode::DRIVE) + ".txt");
        std::string type;
        double time, x;
        int count[2];
        file >> type >> time >> count[0] >> count[1];
        std::cout << "5," << time << ',' << count[0] << ',' << count[1] << ',' << bottom << '\n';
        for (int k = 0; k < 2; ++k) {
            for (int j = 0; j < count[k]; ++j) {
                file >> x;
                std::cout << "6," << k << ',' << j << ',' << x << '\n';
            }
        }
    }
    ChSystemSMC sys;
    Setup(sys);
    RoboSimianURDF robot;
    Prepare(robot, LocomotionMode::DRIVE);
    robot.Construct(sys);
    robot.LoadCheckpoint();
    robot.FixTorso(false);
    auto mat = chrono_types::make_shared<ChContactMaterialSMC>();
    mat->SetFriction(0.8f);
    auto floor = chrono_types::make_shared<ChBodyEasyBox>(20, 20, 1, 1000, false, true, mat);
    floor->SetPos(ChVector3d(shift, shift, bottom + 1e-4 - 0.5));
    floor->SetFixed(true);
    sys.Add(floor);
    // LoadCheckpoint has initialized the collision system.
    sys.GetCollisionSystem()->BindItem(floor);
    for (int step = 0; step < 30; ++step) {
        robot.UpdateActuation(sys.GetChTime());
        sys.DoStepDynamics(dt);
        std::cout << "7," << step;
        Motion(*robot.GetTorsoBody());
        for (const auto& w : robot.GetWheelBodies()) {
            Put(w->GetPos());
            Put(w->GetContactForce());
        }
        std::cout << '\n';
    }
}

void Wheel() {
    ChSystemSMC sys;
    Setup(sys);
    RoboSimianURDF robot;
    Prepare(robot, LocomotionMode::DRIVE);
    robot.Construct(sys);
    robot.GetURDF().GetChMotor("limb1_joint8")->SetMotorFunction(chrono_types::make_shared<ChFunctionConst>(2));
    robot.GetURDF().GetChMotor("limb3_joint8")->SetMotorFunction(chrono_types::make_shared<ChFunctionConst>(-1));
    for (int step = 0; step < 10; ++step)
        sys.DoStepDynamics(dt);
    std::cout << "8";
    for (const char* name : {"limb1_joint8", "limb2_joint8", "limb3_joint8", "limb4_joint8"})
        Put(std::dynamic_pointer_cast<ChLinkMotorRotation>(robot.GetURDF().GetChMotor(name))->GetMotorAngle());
    ChState x(sys.GetNumCoordsPosLevel(), &sys);
    ChStateDelta v(sys.GetNumCoordsVelLevel(), &sys);
    double time;
    sys.StateGather(x, v, time);
    for (int i = 4; i > 0; --i)
        Put(v(v.size() - i));
    std::cout << '\n';
}

int main(int argc, char** argv) {
    SetChronoDataPath(std::string(argv[1]) + "/");
    out = argv[2];
    iterations = std::atoi(argv[3]);
    shift = std::atof(argv[4]);
    // LoadCheckpoint and the parser report on the standard output.
    std::ofstream csv(out + "/cpp.csv");
    auto* console = std::cout.rdbuf(csv.rdbuf());
    std::cout << std::setprecision(17);
    Model();
    Actuation(LocomotionMode::DRIVE);
    Drive();
    Wheel();
    std::cout.rdbuf(console);
}
CPP
cd "$out"
lib=$(dirname "$(find "$urdf/lib" -name 'liburdfdom_model.so*' | head -n 1)")
"${CXX:-$compiler}" -std=c++17 -O2 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -ffunction-sections -fdata-sections \
    -I"$out" -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" -isystem "$yaml" \
    -I"$urdf/include" -I"$urdf/include/urdfdom" -I"$urdf/include/urdfdom_headers" "$out/urdf.cpp" \
    "$root/src/chrono_parsers/urdf/ChParserURDF.cpp" "$root/src/chrono_models/robot/ChRobotActuation.cpp" \
    "$root/src/chrono_models/robot/robosimian/RoboSimian.cpp" "$root/src/chrono_models/robot/robosimian/RoboSimianURDF.cpp" \
    -Wl,--gc-sections -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -L"$lib" -Wl,-rpath-link,"$lib" -lurdfdom_model \
    -lconsole_bridge -ltinyxml2 -o "$out/urdf"
LD_LIBRARY_PATH="$lib:${LD_LIBRARY_PATH:-}" "$out/urdf" "$data" "$out" "$iterations" "$shift" > "$out/log.txt" 2>&1
sed -i '/^Open file/d' "$out/cpp.csv"
