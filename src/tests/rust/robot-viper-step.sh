#!/usr/bin/env bash
# Usage: bash src/tests/rust/robot-viper-step.sh BUILD OUT [ITERATIONS] (shared Chrono_core)
# Headerless CSV of the real Viper rover (real wheel meshes) stepped in the air: ChSystemNSC with Bullet collision
# and gravity -9.81 m/s^2 along Z, the rover at (0, 0, 0.5) with no other body, ChSolverBB with ITERATIONS
# iterations (default 20000, so that the solve of the redundant suspension loops converges: 10000 and 40000
# iterations give states within 1e-11 and drive motor torques within 1e-8 of it) and tolerance zero. Each step sets
# the driver inputs, calls Viper::Update and DoStepDynamics(1e-3); 200 steps.
#   variant 0: ViperSpeedDriver(0.05, pi), steering 0.25 rad from step 50 and lifting 0.0625 rad from step 100.
#   variant 1: ViperDCMotorControl with the stall torque of V_RF at 450 N m, steering -0.125 rad from step 50 and
#     lifting -0.03125 rad from step 100.
#   kind 0, one row per body after the step for steps 9, 19, ..., 199: 0, variant, step, body (rover bodies in
#     creation order), the reference frame (ViperPart::GetPos and the other part getters)
#     position xyz, rotation wxyz, linear velocity xyz, angular velocity xyz in the world, linear acceleration xyz,
#     angular acceleration xyz in the world; then the linear and angular acceleration of the reference frame composed
#     from the current center of mass acceleration. The part getters read ChBodyAuxRef::GetFrameRefToAbs, which
#     ChTimestepperEulerImplicitLinearized composes in StateScatter before StateScatterAcceleration
#     (ChTimestepperImplicit.cpp:594-595), so its accelerations are those of the previous step.
#   kind 1, one row per wheel after each step: 1, variant, step, wheel (V_LF, V_RF, V_LB, V_RB), GetWheelContactForce
#     xyz, GetWheelContactTorque xyz, GetWheelAppliedForce xyz, GetWheelAppliedTorque xyz, GetWheelTracTorque, drive
#     shaft speed, drive shaft applied load, steering motor angle, drive motor angle and angle rate (zero under DC
#     motor control), suspension spring length and force (ChLinkTSDA::GetLength, GetForce).
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
iterations=${3:-20000}
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
yaml=${YAML_CPP_INCLUDE_DIR:-$root/src/chrono_thirdparty/yaml-cpp/include}
data=$(cygpath -m "$root/data" 2>/dev/null || echo "$root/data")
cat > "$out/viper_step.cpp" <<'CPP'
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include "chrono/core/ChDataPath.h"
#include "chrono/physics/ChBodyAuxRef.h"
#include "chrono/physics/ChLinkTSDA.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/solver/ChIterativeSolverVI.h"
#include "chrono_models/robot/viper/Viper.h"

using namespace chrono;
using namespace chrono::viper;

void Put(const ChVector3d& v) { std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z(); }
void Put(const ChQuaternion<>& q) { std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3(); }

void Run(int variant, int iterations) {
    ChSystemNSC sys;
    sys.SetGravitationalAcceleration(ChVector3d(0, 0, -9.81));
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    sys.SetSolverType(ChSolver::Type::BARZILAIBORWEIN);
    sys.GetSolver()->AsIterative()->SetMaxIterations(iterations);
    sys.GetSolver()->AsIterative()->SetTolerance(0);

    std::shared_ptr<ViperDriver> driver;
    std::shared_ptr<ViperSpeedDriver> speed;
    if (variant == 0) {
        speed = chrono_types::make_shared<ViperSpeedDriver>(0.05, CH_PI);
        driver = speed;
    } else {
        auto dc = chrono_types::make_shared<ViperDCMotorControl>();
        dc->SetMotorStallTorque(450, V_RF);
        driver = dc;
    }
    Viper viper(&sys, ViperWheelType::RealWheel);
    viper.SetDriver(driver);
    viper.Initialize(ChFrame<>(ChVector3d(0, 0, 0.5), QUNIT));

    std::vector<std::shared_ptr<ChLinkTSDA>> springs;
    for (auto& l : sys.GetLinks())
        if (auto s = std::dynamic_pointer_cast<ChLinkTSDA>(l))
            springs.push_back(s);
    const double dt = 1e-3;
    for (int step = 0; step < 200; ++step) {
        if (step >= 50)
            driver->SetSteering(variant == 0 ? 0.25 : -0.125);
        if (step >= 100)
            driver->SetLifting(variant == 0 ? 0.0625 : -0.03125);
        viper.Update();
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
        for (int w = 0; w < 4; ++w) {
            auto id = static_cast<ViperWheelID>(w);
            std::cout << "1," << variant << ',' << step << ',' << w;
            Put(viper.GetWheelContactForce(id));
            Put(viper.GetWheelContactTorque(id));
            Put(viper.GetWheelAppliedForce(id));
            Put(viper.GetWheelAppliedTorque(id));
            auto shaft = viper.GetDriveshaft(id);
            std::cout << ',' << viper.GetWheelTracTorque(id) << ',' << shaft->GetPosDt() << ','
                      << shaft->GetAppliedLoad() << ',' << viper.GetSteerMotor(id)->GetMotorAngle();
            if (auto m = viper.GetDriveMotor(id))
                std::cout << ',' << m->GetMotorAngle() << ',' << m->GetMotorAngleDt();
            else
                std::cout << ",0,0";
            std::cout << ',' << springs[w]->GetLength() << ',' << springs[w]->GetForce() << '\n';
        }
    }
}

int main(int argc, char** argv) {
    SetChronoDataPath(std::string(argv[1]) + "/");
    int iterations = argc > 2 ? std::atoi(argv[2]) : 20000;
    std::cout << std::setprecision(17);
    Run(0, iterations);
    Run(1, iterations);
}
CPP
cd "$out"
"${CXX:-$compiler}" -std=c++17 -O2 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" -isystem "$yaml" \
    "$out/viper_step.cpp" "$root/src/chrono_models/robot/viper/Viper.cpp" \
    -Wl,--gc-sections -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/viper_step"
"$out/viper_step" "$data" "$iterations" > "$out/cpp.csv"
