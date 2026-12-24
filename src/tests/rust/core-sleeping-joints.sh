#!/usr/bin/env bash
# bash core-sleeping-joints.sh BUILD OUT. ChSystem::ManageSleepingBodies with links, on a ChSystemNSC with sleeping
# allowed, no gravity, the default PSOR solver and steps of 1e-3 s. Every ChLink requires waking
# (ChLinkBase::IsRequiringWaking): a link wakes a sleeping body, and clears a candidate, whose partner is neither
# asleep nor a candidate. Unlike a contact, a link to a fixed body counts. Bodies of 1 kg and unit inertia. Scenes:
#   0 Two bodies at (0, 0, 0) and (1, 0, 0) m joined by a ChLinkDistance between their centres move together at
#     (0.05, 0, 0) m/s: both fall asleep in the same step after 0.6 s and the rod between two inactive bodies leaves
#     the solve. 800 steps.
#   1 The same rod; body 0 is put to sleep before the first step (ChBody::SetSleeping) and body 1 moves at
#     (0, 0.5, 0) m/s: the rod wakes body 0. 300 steps.
#   2 Body 1 at (1, 0, 0) m hangs by a ChLinkDistance from the centre of the fixed body 0 at the origin and turns
#     slowly about it at (0, 0.02, 0) m/s: the fixed body keeps it awake. 800 steps.
# Each row: scene, step, body, asleep, position (3), quaternion (w x y z), velocity (3) and angular velocity in
# world axes (3) of the bodies other than the fixed one. SI units, no header, 17 significant digits.
set -euo pipefail
build=$(realpath "${1:?Provide the shared Chrono_core build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/core-sleeping-joints.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChLinkDistance.h"
#include <iomanip>
#include <iostream>
#include <stdexcept>

using namespace chrono;

int main() {
    std::cout << std::setprecision(17);
    const double dt = 1e-3;
    for (int scene : {0, 1, 2}) {
        ChSystemNSC sys;
        sys.SetGravitationalAcceleration({0, 0, 0});
        sys.SetSleepingAllowed(true);
        std::shared_ptr<ChBody> bodies[2];
        for (int i = 0; i < 2; ++i) {
            bodies[i] = chrono_types::make_shared<ChBody>();
            bodies[i]->SetPos({double(i), 0, 0});
            sys.AddBody(bodies[i]);
        }
        if (scene == 0) {
            bodies[0]->SetPosDt({0.05, 0, 0});
            bodies[1]->SetPosDt({0.05, 0, 0});
        } else if (scene == 1) {
            bodies[0]->SetSleeping(true);
            bodies[1]->SetPosDt({0, 0.5, 0});
        } else {
            bodies[0]->SetFixed(true);
            bodies[1]->SetPosDt({0, 0.02, 0});
        }
        auto rod = chrono_types::make_shared<ChLinkDistance>();
        rod->Initialize(bodies[0], bodies[1], false, ChVector3d(0, 0, 0), ChVector3d(1, 0, 0));
        sys.AddLink(rod);
        const int steps = scene == 1 ? 300 : 800;
        for (int step = 1; step <= steps; ++step) {
            if (!sys.DoStepDynamics(dt))
                throw std::runtime_error("Step failed");
            for (int i = scene == 2 ? 1 : 0; i < 2; ++i) {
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
"$tmp/reference" > "$out/core-sleeping-joints.csv"
