#!/usr/bin/env bash
# bash core-gravity-update.sh BUILD OUT. Gravity and mass changed between steps of a ChSystem: ChBody caches its
# weight at ChSystem::Update (ChBody.cpp:188, :550), which runs at the end of each step and at its start only when
# the system is out of date (ChSystem.cpp:1662, :1670). Free bodies, dt 0.1 s, 6 steps; gravity -10 m/s^2 along Y,
# -20 after step 1 and -5 after step 3. Scene 0 is a ChSystemNSC, scene 1 a ChSystemSMC, scene 2 a ChSystemNSC with
# a sphere resting on a fixed box (contacts in every step) and a free body, scene 3 a ChSystemNSC with ForceUpdate
# before step 4, scene 4 a ChSystemNSC where a second body is added after step 3 and the mass of the first body
# doubles after step 4. Each row: scene, step, time, the number of reported bodies (1 or 2), then the Y position
# and Y velocity of two bodies (zeros for a body that does not exist yet).
set -euo pipefail
build=$(realpath "${1:?Provide the shared Chrono_core build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/core-gravity-update.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/physics/ChBodyEasy.h"
#include <cmath>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>

using namespace chrono;

int main() {
    std::cout << std::setprecision(17);
    const double dt = 0.1;
    for (int scene : {0, 1, 2, 3, 4}) {
        std::unique_ptr<ChSystem> sys;
        if (scene == 1)
            sys = std::make_unique<ChSystemSMC>();
        else
            sys = std::make_unique<ChSystemNSC>();
        sys->SetGravitationalAcceleration({0, -10, 0});
        std::shared_ptr<ChBody> body, second;
        if (scene == 2) {
            sys->SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
            auto material = chrono_types::make_shared<ChContactMaterialNSC>();
            material->SetRestitution(0);
            auto floor = chrono_types::make_shared<ChBodyEasyBox>(4, 1, 4, 1000, false, true, material);
            floor->SetPos({0, -0.5, 0});
            floor->SetFixed(true);
            sys->AddBody(floor);
            body = chrono_types::make_shared<ChBodyEasySphere>(0.5, 1000 / (4.0 / 3 * CH_PI * 0.125), false, true, material);
            body->SetPos({0, 0.5, 0});
            // A free body away from the contact shows the gravity of each step.
            second = chrono_types::make_shared<ChBody>();
            second->SetMass(1);
            second->SetPos({5, 1, 0});
            sys->AddBody(second);
        } else {
            body = chrono_types::make_shared<ChBody>();
            body->SetMass(1);
            body->SetPos({0, 1, 0});
        }
        sys->AddBody(body);
        for (int step = 1; step <= 6; ++step) {
            if (scene == 3 && step == 4)
                sys->ForceUpdate();
            if (!sys->DoStepDynamics(dt))
                throw std::runtime_error("Step failed");
            std::cout << scene << ',' << step << ',' << sys->GetChTime() << ',' << (second ? 2 : 1) << ','
                      << body->GetPos().y() << ',' << body->GetPosDt().y();
            if (second)
                std::cout << ',' << second->GetPos().y() << ',' << second->GetPosDt().y();
            else
                std::cout << ",0,0";
            std::cout << '\n';
            if (step == 1)
                sys->SetGravitationalAcceleration({0, -20, 0});
            if (step == 3)
                sys->SetGravitationalAcceleration({0, -5, 0});
            if (scene == 4 && step == 3) {
                second = chrono_types::make_shared<ChBody>();
                second->SetMass(3);
                second->SetPos({2, 1, 0});
                sys->AddBody(second);
            }
            if (scene == 4 && step == 4)
                body->SetMass(2);
        }
    }
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" \
    "$tmp/reference.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/core-gravity-update.csv"
