#!/usr/bin/env bash
# Usage: bash src/tests/rust/robot-curiosity-step.sh BUILD OUT [ITERATIONS] (shared Chrono_core)
# Headerless CSV of the Curiosity rover (full chassis, real wheels) stepped in the air: ChSystemNSC with Bullet
# collision and gravity -9.81 m/s^2 along Z, the rover at (0, 0, 0.5) with no other body, ChSolverBB with ITERATIONS
# iterations (default 2000) and tolerance zero. The solve of the redundant differential loops stalls: 4096, 20000
# and 80000 iterations differ from 2000 by up to 4.6e-8 in velocities, 6.8e-5 in accelerations and 2.3e-5 N m in
# drive motor torques, while 1000 iterations differ from 2000 by 1e-6, 5e-3 and 2e-3.
# Each step sets the driver inputs, calls Curiosity::Update and DoStepDynamics(1e-3); 200 steps.
#   variant 0: CuriositySpeedDriver(0.05, pi), steering 0.25 rad from step 50, then from step 100 C_LF at 1.6 rad
#     (beyond the 85 degree clamp of Update) and C_RF at -0.5 rad.
#   variant 1: CuriosityDCMotorControl with the stall torque of C_RF at 450 N m, steering -0.125 rad from step 50,
#     then C_RF at -1.7 rad from step 100.
#   The back wheels are not steered one by one: SetSteering(angle, C_LB or C_RB) writes past the end of the
#   four-element steer_angles array.
#   kind 0, one row per body after the step for steps 9, 19, ..., 199: 0, variant, step, body (rover bodies in
#     creation order), the reference frame (CuriosityPart getters through GetFrameRefToAbs) position xyz, rotation
#     wxyz, linear velocity xyz, angular velocity xyz in the world, linear acceleration xyz, angular acceleration xyz
#     in the world (those of the previous step, see robot-viper-step.sh); then the linear and angular acceleration
#     of the reference frame composed from the current center of mass acceleration.
#   kind 1, one row per wheel after each step: 1, variant, step, wheel (C_LF, C_RF, C_LM, C_RM, C_LB, C_RB),
#     GetWheelContactForce xyz, GetWheelContactTorque xyz, GetWheelAppliedForce xyz, GetWheelAppliedTorque xyz,
#     GetWheelTracTorque, drive shaft speed, drive shaft applied load, drive motor angle and angle rate (zero under DC
#     motor control).
#   kind 2, one row per steering motor after each step: 2, variant, step, motor (rocker left, rocker right, bogie
#     left, bogie right), GetMotorAngle, GetMotorAngleDt.
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
iterations=${3:-2000}
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
yaml=${YAML_CPP_INCLUDE_DIR:-$root/src/chrono_thirdparty/yaml-cpp/include}
data=$(cygpath -m "$root/data" 2>/dev/null || echo "$root/data")
cat > "$out/curiosity_step.cpp" <<'CPP'
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include "chrono/core/ChDataPath.h"
#include "chrono/physics/ChBodyAuxRef.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/solver/ChIterativeSolverVI.h"
#include "chrono_models/robot/curiosity/Curiosity.h"

using namespace chrono;
using namespace chrono::curiosity;

void Put(const ChVector3d& v) { std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z(); }
void Put(const ChQuaternion<>& q) { std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3(); }

void Run(int variant, int iterations) {
    ChSystemNSC sys;
    sys.SetGravitationalAcceleration(ChVector3d(0, 0, -9.81));
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    sys.SetSolverType(ChSolver::Type::BARZILAIBORWEIN);
    sys.GetSolver()->AsIterative()->SetMaxIterations(iterations);
    sys.GetSolver()->AsIterative()->SetTolerance(0);

    std::shared_ptr<CuriosityDriver> driver;
    if (variant == 0) {
        driver = chrono_types::make_shared<CuriositySpeedDriver>(0.05, CH_PI);
    } else {
        auto dc = chrono_types::make_shared<CuriosityDCMotorControl>();
        dc->SetMotorStallTorque(450, C_RF);
        driver = dc;
    }
    Curiosity rover(&sys, CuriosityChassisType::FullRover, CuriosityWheelType::RealWheel);
    rover.SetDriver(driver);
    rover.Initialize(ChFrame<>(ChVector3d(0, 0, 0.5), QUNIT));

    const double dt = 1e-3;
    for (int step = 0; step < 200; ++step) {
        if (step == 50)
            driver->SetSteering(variant == 0 ? 0.25 : -0.125);
        if (step == 100) {
            if (variant == 0) {
                driver->SetSteering(1.6, C_LF);
                driver->SetSteering(-0.5, C_RF);
            } else {
                driver->SetSteering(-1.7, C_RF);
            }
        }
        rover.Update();
        sys.DoStepDynamics(dt);
        if (step % 10 == 9) {
            const auto& bodies = sys.GetBodies();
            for (size_t i = 0; i < bodies.size(); ++i) {
                ChFrameMoving<> f = bodies[i]->GetFrameCOMToAbs();
                ChFrameMoving<> now = f;
                if (auto a = std::dynamic_pointer_cast<ChBodyAuxRef>(bodies[i])) {
                    f = a->GetFrameRefToAbs();
                    now = bodies[i]->GetFrameCOMToAbs().TransformLocalToParent(ChFrameMoving<>(a->GetFrameRefToCOM()));
                }
                std::cout << "0," << variant << ',' << step << ',' << i;
                Put(f.GetPos());
                Put(f.GetRot());
                Put(f.GetPosDt());
                Put(f.GetAngVelParent());
                Put(f.GetPosDt2());
                Put(f.GetAngAccParent());
                Put(now.GetPosDt2());
                Put(now.GetAngAccParent());
                std::cout << '\n';
            }
        }
        for (int w = 0; w < 6; ++w) {
            auto id = static_cast<CuriosityWheelID>(w);
            std::cout << "1," << variant << ',' << step << ',' << w;
            Put(rover.GetWheelContactForce(id));
            Put(rover.GetWheelContactTorque(id));
            Put(rover.GetWheelAppliedForce(id));
            Put(rover.GetWheelAppliedTorque(id));
            auto shaft = rover.GetDriveshaft(id);
            std::cout << ',' << rover.GetWheelTracTorque(id) << ',' << shaft->GetPosDt() << ',' << shaft->GetAppliedLoad();
            if (auto m = rover.GetDriveMotor(id))
                std::cout << ',' << m->GetMotorAngle() << ',' << m->GetMotorAngleDt();
            else
                std::cout << ",0,0";
            std::cout << '\n';
        }
        for (int k = 0; k < 4; ++k) {
            auto m = k < 2 ? rover.GetRockerSteerMotor(k) : rover.GetBogieSteerMotor(k - 2);
            std::cout << "2," << variant << ',' << step << ',' << k << ',' << m->GetMotorAngle() << ',' << m->GetMotorAngleDt() << '\n';
        }
    }
}

int main(int argc, char** argv) {
    SetChronoDataPath(std::string(argv[1]) + "/");
    int iterations = argc > 2 ? std::atoi(argv[2]) : 2000;
    std::cout << std::setprecision(17);
    Run(0, iterations);
    Run(1, iterations);
}
CPP
cd "$out"
"${CXX:-$compiler}" -std=c++17 -O2 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" -isystem "$yaml" \
    "$out/curiosity_step.cpp" "$root/src/chrono_models/robot/curiosity/Curiosity.cpp" \
    -Wl,--gc-sections -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/curiosity_step"
"$out/curiosity_step" "$data" "$iterations" > "$out/cpp.csv"
