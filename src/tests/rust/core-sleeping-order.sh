#!/usr/bin/env bash
# bash core-sleeping-order.sh BUILD OUT. ChSystem::ManageSleepingBodies visits the links once per step, in the order
# they were added to the system (ChAssembly::linklist). A ChSystemNSC with sleeping allowed, no gravity, the default
# PSOR solver and steps of 1e-3 s. Bodies of 1 kg and unit inertia: A at (0, 0, 0), B at (1, 0, 0) and C at
# (2, 0, 0) m. A and B are asleep before the first step (ChBody::SetSleeping); C moves at (0, 0.5, 0) m/s. A
# ChLinkDistance joins the centres of B and C (length 1 m), and a spring-damper joins A and B (stiffness 10, damping
# 1, at rest). Scenes:
#   0 ChLinkTSDA A-B (centres, rest length 1 m) added before the rod B-C: the rod wakes B, and the spring wakes A one
#     step later.
#   1 The rod B-C added before the ChLinkTSDA A-B: both wake in the first step.
#   2 ChLinkRSDA A-B (frame at (0.5, 0, 0), axis Z) added before the rod B-C.
#   3 The rod B-C added before the ChLinkRSDA A-B.
# Each row: scene, step, body, asleep, position (3), quaternion (w x y z), velocity (3) and angular velocity in world
# axes (3). 40 steps. SI units, no header, 17 significant digits.
set -euo pipefail
build=$(realpath "${1:?Provide the shared Chrono_core build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/core-sleeping-order.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChLinkDistance.h"
#include "chrono/physics/ChLinkRSDA.h"
#include "chrono/physics/ChLinkTSDA.h"
#include <iomanip>
#include <iostream>
#include <stdexcept>

using namespace chrono;

int main() {
    std::cout << std::setprecision(17);
    const double dt = 1e-3;
    for (int scene : {0, 1, 2, 3}) {
        ChSystemNSC sys;
        sys.SetGravitationalAcceleration({0, 0, 0});
        sys.SetSleepingAllowed(true);
        std::shared_ptr<ChBody> bodies[3];
        for (int i = 0; i < 3; ++i) {
            bodies[i] = chrono_types::make_shared<ChBody>();
            bodies[i]->SetPos({double(i), 0, 0});
            sys.AddBody(bodies[i]);
        }
        bodies[0]->SetSleeping(true);
        bodies[1]->SetSleeping(true);
        bodies[2]->SetPosDt({0, 0.5, 0});
        auto rod = chrono_types::make_shared<ChLinkDistance>();
        rod->Initialize(bodies[1], bodies[2], false, ChVector3d(1, 0, 0), ChVector3d(2, 0, 0));
        std::shared_ptr<ChLink> spring;
        if (scene < 2) {
            auto tsda = chrono_types::make_shared<ChLinkTSDA>();
            tsda->Initialize(bodies[0], bodies[1], false, ChVector3d(0, 0, 0), ChVector3d(1, 0, 0));
            tsda->SetRestLength(1);
            tsda->SetSpringCoefficient(10);
            tsda->SetDampingCoefficient(1);
            spring = tsda;
        } else {
            auto rsda = chrono_types::make_shared<ChLinkRSDA>();
            rsda->Initialize(bodies[0], bodies[1], ChFrame<>(ChVector3d(0.5, 0, 0), QUNIT));
            rsda->SetSpringCoefficient(10);
            rsda->SetDampingCoefficient(1);
            spring = rsda;
        }
        if (scene % 2 == 0) {
            sys.AddLink(spring);
            sys.AddLink(rod);
        } else {
            sys.AddLink(rod);
            sys.AddLink(spring);
        }
        for (int step = 1; step <= 40; ++step) {
            if (!sys.DoStepDynamics(dt))
                throw std::runtime_error("Step failed");
            for (int i = 0; i < 3; ++i) {
                const auto& b = bodies[i];
                auto q = b->GetRot();
                std::cout << scene << ',' << step << ',' << i << ',' << (b->IsSleeping() ? 1 : 0);
                std::cout << ',' << b->GetPos().x() << ',' << b->GetPos().y() << ',' << b->GetPos().z();
                std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
                for (const auto& v : {b->GetPosDt(), b->GetAngVelParent()})
                    std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
                std::cout << '\n';
            }
        }
    }
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$build" -isystem "$eigen" \
    "$tmp/reference.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/core-sleeping-order.csv"
