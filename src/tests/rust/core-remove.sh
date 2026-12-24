#!/usr/bin/env bash
# bash core-remove.sh BUILD OUT. ChSystem::RemoveBody and RemoveLink during a simulation of a ChSystemNSC with Bullet
# detection, sleeping allowed, minimum bounce speed 0.15 m/s, gravity (0, 0, -9.81) and steps of 2e-3 s. Bodies, in the
# order in which they are added (mass 1 kg and inertia 0.02 kg m2 unless noted):
#   0 fixed floor, box 8 x 4 x 0.2 m, centre at (2, 0, -0.1); 1 box of side 0.4 m, 2 kg and 0.05 kg m2 at (0, 0, 0.2);
#   2 sphere of radius 0.2 m at (0.05, 0.02, 0.6); 3 sphere of radius 0.1 m at (0.1, 0.02, 0.9); 4 no shape at
#   (2, 0, 1); 5 no shape at (3, 0, 1); 6 no shape at (4, 0, 1), spinning at (0, 0, 2) rad/s; 7 a body without shape at
#   (5, 0, 1) that sleeps from the start.
# Links, in order: ChLinkDistance 0-4 from (1.5, 0, 1.5) to the centre of 4; ChLinkTSDA 0-5 from (3, 0, 2) to the centre
# of 5 (rest length 0.9 m, 200 N/m, 2 N s/m); ChLinkRSDA 0-6 with its frame at 6 (3 N m/rad, 0.1 N m s/rad);
# ChLinkMateSpherical 0-7 at (5, 0.3, 1).
# Before step 11 RemoveLink of the spherical mate, before 21 RemoveBody of 3 (it lies on 2), before 31 RemoveLink of the
# rod, before 36 of the TSDA, before 41 of the RSDA, before 46 RemoveBody of 1, before 51 AddBody of 8 (a sphere of
# radius 0.1 m at (1, 0, 0.1), then ChCollisionSystem::BindItem, without which a body added to an initialized
# collision system has no contacts), before 56 RemoveBody of 4.
# Each row: step, body, GetNumBodies, GetNumBodiesActive, GetNumBodiesSleeping, GetNumBodiesFixed, GetNumLinks, asleep,
# position (3), quaternion (w x y z), velocity (3), angular velocity in world axes (3), for each body of the system
# except the floor. 80 steps. SI units, no header, 17 significant digits.
set -euo pipefail
build=$(realpath "${1:?Provide the shared Chrono_core build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/core-remove.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/physics/ChLinkDistance.h"
#include "chrono/physics/ChLinkMate.h"
#include "chrono/physics/ChLinkRSDA.h"
#include "chrono/physics/ChLinkTSDA.h"
#include "chrono/physics/ChSystemNSC.h"
#include <iomanip>
#include <iostream>
#include <map>
#include <stdexcept>

using namespace chrono;

int main() {
    std::cout << std::setprecision(17);
    ChSystemNSC sys;
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    sys.SetMinBounceSpeed(0.15);
    sys.SetSleepingAllowed(true);
    sys.SetGravitationalAcceleration({0, 0, -9.81});
    auto material = chrono_types::make_shared<ChContactMaterialNSC>();
    std::map<int, std::shared_ptr<ChBody>> bodies;
    auto add = [&](int id, double mass, double inertia, const ChVector3d& pos,
                   std::shared_ptr<ChCollisionShape> shape) {
        auto body = chrono_types::make_shared<ChBody>();
        body->SetMass(mass);
        body->SetInertiaXX({inertia, inertia, inertia});
        body->SetPos(pos);
        if (shape)
            body->AddCollisionShape(shape);
        body->EnableCollision(true);
        body->SetFixed(id == 0);
        sys.AddBody(body);
        bodies[id] = body;
    };
    auto sphere = [&](double r) { return chrono_types::make_shared<ChCollisionShapeSphere>(material, r); };
    add(0, 1, 1, {2, 0, -0.1}, chrono_types::make_shared<ChCollisionShapeBox>(material, 8, 4, 0.2));
    add(1, 2, 0.05, {0, 0, 0.2}, chrono_types::make_shared<ChCollisionShapeBox>(material, 0.4, 0.4, 0.4));
    add(2, 1, 0.02, {0.05, 0.02, 0.6}, sphere(0.2));
    add(3, 1, 0.02, {0.1, 0.02, 0.9}, sphere(0.1));
    for (int id = 4; id <= 7; ++id)
        add(id, 1, 0.02, {double(id) - 2, 0, 1}, nullptr);
    bodies[6]->SetAngVelParent({0, 0, 2});
    bodies[7]->SetSleeping(true);
    auto rod = chrono_types::make_shared<ChLinkDistance>();
    rod->Initialize(bodies[0], bodies[4], false, ChVector3d(1.5, 0, 1.5), ChVector3d(2, 0, 1));
    sys.AddLink(rod);
    auto tsda = chrono_types::make_shared<ChLinkTSDA>();
    tsda->Initialize(bodies[0], bodies[5], false, ChVector3d(3, 0, 2), ChVector3d(3, 0, 1));
    tsda->SetRestLength(0.9);
    tsda->SetSpringCoefficient(200);
    tsda->SetDampingCoefficient(2);
    sys.AddLink(tsda);
    auto rsda = chrono_types::make_shared<ChLinkRSDA>();
    rsda->Initialize(bodies[0], bodies[6], ChFrame<>(ChVector3d(4, 0, 1), QUNIT));
    rsda->SetSpringCoefficient(3);
    rsda->SetDampingCoefficient(0.1);
    sys.AddLink(rsda);
    auto ball = chrono_types::make_shared<ChLinkMateSpherical>();
    ball->Initialize(bodies[0], bodies[7], false, ChVector3d(5, 0.3, 1), ChVector3d(5, 0.3, 1));
    sys.AddLink(ball);
    auto remove = [&](int id) {
        sys.RemoveBody(bodies[id]);
        bodies.erase(id);
    };
    for (int step = 1; step <= 80; ++step) {
        switch (step) {
            case 11: sys.RemoveLink(ball); break;
            case 21: remove(3); break;
            case 31: sys.RemoveLink(rod); break;
            case 36: sys.RemoveLink(tsda); break;
            case 41: sys.RemoveLink(rsda); break;
            case 46: remove(1); break;
            case 51:
                add(8, 1, 0.02, {1, 0, 0.1}, sphere(0.1));
                sys.GetCollisionSystem()->BindItem(bodies[8]);
                break;
            case 56: remove(4); break;
        }
        if (!sys.DoStepDynamics(2e-3))
            throw std::runtime_error("Step failed");
        for (const auto& [id, b] : bodies) {
            if (id == 0)
                continue;
            const auto q = b->GetRot();
            std::cout << step << ',' << id << ',' << sys.GetNumBodies() << ',' << sys.GetNumBodiesActive() << ','
                      << sys.GetNumBodiesSleeping() << ',' << sys.GetNumBodiesFixed() << ',' << sys.GetNumLinks()
                      << ',' << (b->IsSleeping() ? 1 : 0);
            std::cout << ',' << b->GetPos().x() << ',' << b->GetPos().y() << ',' << b->GetPos().z();
            std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
            for (const auto& v : {b->GetPosDt(), b->GetAngVelParent()})
                std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
            std::cout << '\n';
        }
    }
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$root/src/chrono/collision/bullet" \
    -I"$build" -isystem "$eigen" "$tmp/reference.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core \
    -o "$tmp/reference"
"$tmp/reference" > "$out/core-remove.csv"
