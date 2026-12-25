#!/usr/bin/env bash
# Usage: bash src/tests/rust/robot-rover.sh BUILD OUT [ITERATIONS] (shared Chrono_core)
# Headerless cpp.csv of the real Viper (rover 0) and Curiosity (rover 1) with their collision meshes: ChSystemNSC (kind 1: ChSystemSMC) with
# Bullet collision, gravity -9.81 m/s^2 along Z, steps of 1 ms and ChSolverBB with ITERATIONS iterations (default 20000)
# and tolerance zero.
#   kind 0, one row per body pair in contact, for the real wheels on a floor of 20 m x 20 m x 1 m that they enter by 2 mm:
#     0, rover, body 1, body 2, number of contacts, smallest distance. The floor is the body after the rover. Its top is at
#     z = 0.2475 m (Viper) or 0.4965 m (Curiosity); the chassis reference frame starts at (0, 0, 0.5) m in all runs.
#   kinds 1 to 3, one row per step: kind, rover, step, chassis reference frame position xyz, rotation wxyz, linear and
#     angular velocity xyz in the world; then for each wheel its angular velocity xyz and contact force xyz.
#     1: in a ChSystemSMC on a floor at z = 0.2052 m or 0.4405 m with wheels of the simplified geometry, the rover
#        rolled by 0.02 rad and pitched by 0.01 rad: a wheel touches at a corner of its rim (a level wheel touches along a
#        line, where equal triangles tie and rounding picks the contact points), speed driver (ramp 0, 2 rad/s), steering 0.25 rad from
#        step 5; 10 steps.
#     2: in the air with SetChassisFixed(true) (Viper) or FixChassis(true) (Curiosity) and the same driver; a Curiosity
#        has FixSuspension(true) from step 5 and FixSuspension(false) and FixChassis(false) from step 10; 20 steps.
#     3: in the air with that speed driver, without steering, and a ChLoadBodyForce and a ChLoadBodyTorque on each wheel w, in world axes: force
#        (10 + w, -20, 90 + 5 w) N at the wheel reference point plus (0, 0, -0.25) m of the start, torque
#        (1, 2 - w, 0.5) N m; 10 steps.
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
cat > "$out/rover.cpp" <<'CPP'
#include <algorithm>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <map>
#include "chrono/core/ChDataPath.h"
#include "chrono/physics/ChBodyEasy.h"
#include "chrono/physics/ChContactContainer.h"
#include "chrono/physics/ChLoadContainer.h"
#include "chrono/physics/ChLoadsBody.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/solver/ChIterativeSolverVI.h"
#include "chrono_models/robot/curiosity/Curiosity.h"
#include "chrono_models/robot/viper/Viper.h"

using namespace chrono;

void Put(const ChVector3d& v) { std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z(); }
void Put(const ChQuaternion<>& q) { std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3(); }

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

void Settings(ChSystem& sys, int iterations) {
    sys.SetGravitationalAcceleration(ChVector3d(0, 0, -9.81));
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    sys.SetSolverType(ChSolver::Type::BARZILAIBORWEIN);
    sys.GetSolver()->AsIterative()->SetMaxIterations(iterations);
    sys.GetSolver()->AsIterative()->SetTolerance(0);
}

void Floor(ChSystem& sys, double height) {
    // As DefaultContactMaterial of the rovers.
    auto material = ChContactMaterial::DefaultMaterial(sys.GetContactMethod());
    material->SetFriction(0.4f);
    material->SetRestitution(0);
    if (auto smooth = std::dynamic_pointer_cast<ChContactMaterialSMC>(material)) {
        smooth->SetYoungModulus(2e7f);
        smooth->SetPoissonRatio(0.3f);
    }
    auto floor = chrono_types::make_shared<ChBodyEasyBox>(20, 20, 1, 1000, false, true, material);
    floor->SetPos(ChVector3d(0, 0, height - 0.5));
    floor->SetFixed(true);
    sys.AddBody(floor);
}

void Contacts(ChSystem& sys, int rover) {
    sys.DoStepDynamics(1e-3);
    auto pairs = chrono_types::make_shared<Pairs>();
    for (size_t i = 0; i < sys.GetBodies().size(); ++i)
        pairs->index[sys.GetBodies()[i].get()] = int(i);
    sys.GetContactContainer()->ReportAllContacts(pairs);
    for (auto& p : pairs->pairs)
        std::cout << "0," << rover << ',' << p.first.first << ',' << p.first.second << ',' << p.second.first << ',' << p.second.second << '\n';
}

template <class Rover, class Wheel, int wheels, class Driver>
void Run(int kind, int rover_index, ChSystem& sys, Rover& rover, Driver& driver) {
    auto wheel = [&](int w) { return rover.GetWheel(static_cast<Wheel>(w))->GetBody(); };
    if (kind == 3) {
        auto container = chrono_types::make_shared<ChLoadContainer>();
        sys.Add(container);
        for (int w = 0; w < wheels; ++w) {
            auto point = wheel(w)->GetFrameRefToAbs().GetPos() + ChVector3d(0, 0, -0.25);
            container->Add(chrono_types::make_shared<ChLoadBodyForce>(wheel(w), ChVector3d(10 + w, -20, 90 + 5 * w), false, point, false));
            container->Add(chrono_types::make_shared<ChLoadBodyTorque>(wheel(w), ChVector3d(1, 2 - w, 0.5), false));
        }
    }
    const int steps = kind == 2 ? 20 : 10;
    for (int step = 0; step < steps; ++step) {
        if constexpr (wheels == 6) {
            if (kind == 2 && step % 5 == 0) {
                rover.FixChassis(step < 10);
                rover.FixSuspension(step == 5);
            }
        }
        if (kind != 3 && step >= 5)
            driver.SetSteering(0.25);
        rover.Update();
        sys.DoStepDynamics(1e-3);
        const auto& f = rover.GetChassis()->GetBody()->GetFrameRefToAbs();
        std::cout << kind << ',' << rover_index << ',' << step;
        Put(f.GetPos());
        Put(f.GetRot());
        Put(f.GetPosDt());
        Put(f.GetAngVelParent());
        for (int w = 0; w < wheels; ++w) {
            Put(rover.GetWheelAngVel(static_cast<Wheel>(w)));
            Put(rover.GetWheelContactForce(static_cast<Wheel>(w)));
        }
        std::cout << '\n';
    }
}

int main(int argc, char** argv) {
    SetChronoDataPath(std::string(argv[1]) + "/");
    const int iterations = std::atoi(argv[2]);
    std::cout << std::setprecision(17);
    for (int kind = 0; kind < 4; ++kind) {
        {
            ChSystemNSC hard;
            ChSystemSMC smooth;
            ChSystem& sys = kind == 1 ? static_cast<ChSystem&>(smooth) : hard;
            Settings(sys, kind ? iterations : 1);
            viper::Viper rover(&sys, kind == 1 ? viper::ViperWheelType::SimpleWheel : viper::ViperWheelType::RealWheel);
            auto driver = chrono_types::make_shared<viper::ViperSpeedDriver>(0, 2);
            rover.SetDriver(driver);
            rover.SetChassisFixed(kind == 2);
            rover.Initialize(ChFrame<>(ChVector3d(0, 0, 0.5), kind == 1 ? QuatFromAngleX(0.02) * QuatFromAngleY(0.01) : QUNIT));
            if (kind < 2)
                Floor(sys, kind ? 0.2052 : 0.2475);
            if (kind)
                Run<viper::Viper, viper::ViperWheelID, 4>(kind, 0, sys, rover, *driver);
            else
                Contacts(sys, 0);
        }
        {
            ChSystemNSC hard;
            ChSystemSMC smooth;
            ChSystem& sys = kind == 1 ? static_cast<ChSystem&>(smooth) : hard;
            Settings(sys, kind ? iterations : 1);
            curiosity::Curiosity rover(&sys, curiosity::CuriosityChassisType::FullRover,
                                       kind == 1 ? curiosity::CuriosityWheelType::SimpleWheel : curiosity::CuriosityWheelType::RealWheel);
            auto driver = chrono_types::make_shared<curiosity::CuriositySpeedDriver>(0, 2);
            rover.SetDriver(driver);
            rover.Initialize(ChFrame<>(ChVector3d(0, 0, 0.5), kind == 1 ? QuatFromAngleX(0.02) * QuatFromAngleY(0.01) : QUNIT));
            if (kind < 2)
                Floor(sys, kind ? 0.4405 : 0.4965);
            if (kind)
                Run<curiosity::Curiosity, curiosity::CuriosityWheelID, 6>(kind, 1, sys, rover, *driver);
            else
                Contacts(sys, 1);
        }
    }
}
CPP
cd "$out"
"${CXX:-$compiler}" -std=c++17 -O2 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" -isystem "$yaml" \
    "$out/rover.cpp" "$root/src/chrono_models/robot/viper/Viper.cpp" "$root/src/chrono_models/robot/curiosity/Curiosity.cpp" \
    -Wl,--gc-sections -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/rover"
"$out/rover" "$data" "$iterations" > "$out/cpp.csv"
