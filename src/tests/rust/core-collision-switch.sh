#!/usr/bin/env bash
# bash core-collision-switch.sh BUILD OUT. ChBody::EnableCollision during a simulation with Bullet detection and the
# defaults of each system: disabling removes the collision model of a body from the collision system, enabling adds it
# behind the models that stayed. A fixed floor (box 4 x 4 x 0.2 m, top at z = 0) carries a box of 2 kg (side 0.4 m,
# centre at (0, 0, 0.2)), with a sphere of 1 kg (radius 0.2 m, centre at (0.05, 0.02, 0.6)) on the box and a second
# sphere of 1 kg on the floor (centre at (0.7, 0, 0.2)) that moves at (0.5, 0.1, 0) m/s. Gravity (0, 0, -9.81),
# steps of 2e-3 s, minimum bounce speed 0.15 m/s for NSC. Inertia 0.05 kg m2 for the box, 0.016 for the spheres.
# Scenes:
#   0 ChSystemNSC. The floor is disabled before step 31 and enabled before step 46, the upper sphere before steps 71
#     and 81, the box before steps 101 and 106.
#   1 ChSystemSMC with the same switches, enabled again after 5 steps each (36, 76, 104) because the penalty grows
#     with the overlap.
#   2 ChSystemNSC where the upper sphere starts 0.01 m lower inside of the box and is disabled until step 11, as every
#     ChBody is before EnableCollision(true).
#   3 ChSystemNSC where the box and both spheres are disabled before step 31 and enabled before step 36 in the order
#     upper sphere, lower sphere, box, so the contacts of the upper sphere and the box follow the calls.
# Each row: scene, step, body (0 box, 1 upper sphere, 2 lower sphere), IsCollisionEnabled, number of contacts of the
# system, body hit by the ray from (0.05, 0.02, 2) to (0.05, 0.02, -1) (-1 none, 3 floor), z of the hit (0 for none),
# position (3), quaternion (w x y z), velocity (3), angular velocity in world axes (3). The ray is cast after the
# step, but ChCollisionSystemBullet::RayHit reads the poses of the last detection, which are those before the step.
# 130 steps. SI units, no header, 17 significant digits.
set -euo pipefail
build=$(realpath "${1:?Provide the shared Chrono_core build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/core-collision-switch.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/collision/ChCollisionSystem.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChSystemSMC.h"
#include <iomanip>
#include <iostream>
#include <stdexcept>

using namespace chrono;

int main() {
    std::cout << std::setprecision(17);
    for (int scene : {0, 1, 2, 3}) {
        std::shared_ptr<ChSystem> sys;
        std::shared_ptr<ChContactMaterial> material;
        if (scene == 1) {
            sys = chrono_types::make_shared<ChSystemSMC>();
            material = chrono_types::make_shared<ChContactMaterialSMC>();
        } else {
            auto nsc = chrono_types::make_shared<ChSystemNSC>();
            nsc->SetMinBounceSpeed(0.15);
            sys = nsc;
            material = chrono_types::make_shared<ChContactMaterialNSC>();
        }
        sys->SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
        sys->SetGravitationalAcceleration({0, 0, -9.81});
        std::shared_ptr<ChBody> bodies[4];
        auto add = [&](int id, double mass, double inertia, const ChVector3d& pos,
                       std::shared_ptr<ChCollisionShape> shape) {
            auto body = chrono_types::make_shared<ChBody>();
            body->SetMass(mass);
            body->SetInertiaXX({inertia, inertia, inertia});
            body->SetPos(pos);
            body->AddCollisionShape(shape);
            if (scene != 2 || id != 1)
                body->EnableCollision(true);
            bodies[id] = body;
            sys->AddBody(body);
        };
        add(3, 1, 1, {0, 0, -0.1}, chrono_types::make_shared<ChCollisionShapeBox>(material, 4, 4, 0.2));
        bodies[3]->SetFixed(true);
        add(0, 2, 0.05, {0, 0, 0.2}, chrono_types::make_shared<ChCollisionShapeBox>(material, 0.4, 0.4, 0.4));
        add(1, 1, 0.016, {0.05, 0.02, scene == 2 ? 0.59 : 0.6},
            chrono_types::make_shared<ChCollisionShapeSphere>(material, 0.2));
        add(2, 1, 0.016, {0.7, 0, 0.2}, chrono_types::make_shared<ChCollisionShapeSphere>(material, 0.2));
        bodies[2]->SetPosDt({0.5, 0.1, 0});
        struct Switch {
            int step, body;
            bool state;
        };
        std::vector<Switch> plan;
        if (scene == 0)
            plan = {{31, 3, false}, {46, 3, true}, {71, 1, false}, {81, 1, true}, {101, 0, false}, {106, 0, true}};
        else if (scene == 1)
            plan = {{31, 3, false}, {36, 3, true}, {71, 1, false}, {76, 1, true}, {101, 0, false}, {104, 0, true}};
        else if (scene == 2)
            plan = {{11, 1, true}};
        else
            plan = {{31, 0, false}, {31, 1, false}, {31, 2, false}, {36, 1, true}, {36, 2, true}, {36, 0, true}};
        for (int step = 1; step <= 130; ++step) {
            for (const auto& s : plan)
                if (s.step == step)
                    bodies[s.body]->EnableCollision(s.state);
            if (!sys->DoStepDynamics(2e-3))
                throw std::runtime_error("Step failed");
            ChCollisionSystem::ChRayhitResult ray;
            sys->GetCollisionSystem()->RayHit({0.05, 0.02, 2}, {0.05, 0.02, -1}, ray);
            int hit = -1;
            for (int i = 0; i < 4 && ray.hit; ++i)
                if (ray.hitModel == bodies[i]->GetCollisionModel().get())
                    hit = i;
            for (int i = 0; i < 3; ++i) {
                const auto& b = bodies[i];
                auto q = b->GetRot();
                std::cout << scene << ',' << step << ',' << i << ',' << (b->IsCollisionEnabled() ? 1 : 0) << ','
                          << sys->GetNumContacts() << ',' << hit << ',' << (ray.hit ? ray.abs_hitPoint.z() : 0);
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
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$root/src/chrono/collision/bullet" \
    -I"$build" -isystem "$eigen" "$tmp/reference.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core \
    -o "$tmp/reference"
"$tmp/reference" > "$out/core-collision-switch.csv"
