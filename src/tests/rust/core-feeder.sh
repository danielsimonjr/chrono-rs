#!/usr/bin/env bash
# Usage: bash src/tests/rust/core-feeder.sh BUILD OUT (shared Chrono_core)
# ChFeeder::IntLoadConstraint_Ct (ChFeeder.cpp:68-150) in a compiled ChSystemNSC, step 1e-3 s, default timestepper and
# PSOR solver, gravity 9.81 m/s^2. A sphere of radius 0.5 m, 1 kg, inertia 0.1 kg m^2 over a fixed 8 x 8 x 1 m box
# (top face z = 0) that is the feeder object. Both surfaces: friction 0.4, restitution 0.4f; minimum bounce speed
# 0.15 m/s. Envelope 0.01 m, margin 0; the sphere-plane point is exact. The vibration frame is at (0.5, -0.2, 0.1),
# turned 0.3 rad about Z. In scenes 0 to 3 its angular speed is along Z, the contact normal, so the result does not depend
# on which witness point is B. 300 steps per scene:
#   0 at rest with overlap 1/2048 m, v (0.3, 0.1, 0.05) m/s, w (0, 0, 0.5) rad/s.
#   1 gap 0.005 m within the envelope, vz -0.5 m/s, the same vibration: the feeder writes zero over the normal C/dt
#     term, so the sphere stops at the gap in the first step.
#   2 at rest with overlap 1/2048 m, v (0.3, 0, -0.05) m/s, w (0, 0, -0.25) rad/s: the other sign of the normal speed.
#   3 at rest with overlap 1/2048 m and a zero vibration: the overlap is never recovered.
#   4 scene 1 with v (0.3, 0.1, 0.05) m/s and the tilted w (0.4, -0.3, 0.5) rad/s: the sphere hovers with its witness
#     points 0.005 m apart, so the speeds of the screw motion at pA and at pB differ by 2.5e-3 m/s.
#   5 scene 4 with the sphere added before the floor, and the sphere as the feeder object.
#   6 at rest with overlap 1/2048 m, v (0.3, 0.1, 0) m/s, w (0, 0, 0.5) rad/s: the normal speed is exactly zero, which
#     the feeder takes as positive along the normal from body A to body B.
#   7 scene 6 with the sphere added before the floor: the normal is the opposite one, and the sphere moves back.
# Columns: scene, step, position (3), rotation (w, x, y, z), velocity (3), angular velocity in world axes (3). SI
# units, no header, 17 significant digits.
set -euo pipefail
build=$(realpath "${1:?Chrono_core build directory}")
mkdir -p "${2:?output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
cat > "$tmp/feeder.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <vector>
#include "chrono/collision/ChCollisionSystem.h"
#include "chrono/physics/ChContactContainerNSC.h"
#include "chrono/physics/ChFeeder.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/utils/ChUtilsCreators.h"
using namespace chrono;
using V = ChVector3d;
constexpr double dt = 1e-3;
constexpr double radius = 0.5;

// Exact sphere-plane contact for the pairs that Bullet finds: the floor top is z = 0.
struct Exact : ChCollisionSystem::NarrowphaseCallback {
    ChBody* sphere = nullptr;
    int calls = 0;
    bool OnNarrowphase(ChCollisionInfo& c) override {
        if (++calls > 1)
            throw std::runtime_error("more than one Bullet point for the pair");
        const V p = sphere->GetPos();
        const bool sphere_is_b = c.modelB->GetContactable() == sphere;
        const V n = sphere_is_b ? V(0, 0, 1) : V(0, 0, -1);
        const V on_sphere(p.x(), p.y(), p.z() - radius), on_floor(p.x(), p.y(), 0);
        c.vN = n;
        c.vpA = sphere_is_b ? on_floor : on_sphere;
        c.vpB = sphere_is_b ? on_sphere : on_floor;
        c.distance = p.z() - radius;
        c.eff_radius = radius;
        return true;
    }
};

void print(int scene, int step, const ChBody& b) {
    const V p = b.GetPos(), v = b.GetPosDt(), w = b.GetAngVelParent();
    const auto& q = b.GetRot();
    std::cout << scene << ',' << step << ',' << p.x() << ',' << p.y() << ',' << p.z() << ',' << q.e0() << ','
              << q.e1() << ',' << q.e2() << ',' << q.e3() << ',' << v.x() << ',' << v.y() << ',' << v.z() << ','
              << w.x() << ',' << w.y() << ',' << w.z() << '\n';
}

void drop(int scene, double z, double vz, V v, V w, bool sphere_first = false) {
    const double bounce = 0.15;
    ChSystemNSC sys;
    // ChContactContainerNSC leaves min_bounce_speed uninitialized; set it in every scene.
    sys.SetMinBounceSpeed(bounce);
    auto m = chrono_types::make_shared<ChContactMaterialNSC>();
    m->SetFriction(0.4f);
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    ChCollisionModel::SetDefaultSuggestedEnvelope(0.01);
    ChCollisionModel::SetDefaultSuggestedMargin(0);
    sys.SetGravitationalAcceleration(V(0, 0, -9.81));
    auto floor = chrono_types::make_shared<ChBody>();
    floor->SetFixed(true);
    floor->SetPos(V(0, 0, -0.5));
    floor->EnableCollision(true);
    utils::AddBoxGeometry(floor.get(), m, V(8, 8, 1), VNULL, QUNIT, false);
    if (!sphere_first)
        sys.AddBody(floor);
    auto b = chrono_types::make_shared<ChBody>();
    b->SetMass(1);
    b->SetInertiaXX(V(0.1, 0.1, 0.1));
    b->SetPos(V(0, 0, z));
    b->SetPosDt(V(0, 0, vz));
    b->EnableCollision(true);
    utils::AddSphereGeometry(b.get(), m, radius, VNULL, QUNIT, false);
    sys.AddBody(b);
    if (sphere_first)
        sys.AddBody(floor);
    auto feeder = chrono_types::make_shared<ChFeeder>();
    feeder->SetFeederObject(sphere_first ? b : floor);
    feeder->SetFeederVibration(ChFrame<>(V(0.5, -0.2, 0.1), QuatFromAngleZ(0.3)), v.x(), v.y(), v.z(), w.x(), w.y(), w.z());
    sys.Add(feeder);
    auto exact = chrono_types::make_shared<Exact>();
    exact->sphere = b.get();
    sys.GetCollisionSystem()->RegisterNarrowphaseCallback(exact);
    for (int step = 0; step < 300; ++step) {
        exact->calls = 0;
        if (!sys.DoStepDynamics(dt))
            throw std::runtime_error("step failed");
        print(scene, step, *b);
    }
}

int main() {
    std::cout << std::setprecision(17);
    const double rest = radius - 1. / 2048;
    drop(0, rest, 0, V(0.3, 0.1, 0.05), V(0, 0, 0.5));
    drop(1, radius + 0.005, -0.5, V(0.3, 0.1, 0.05), V(0, 0, 0.5));
    drop(2, rest, 0, V(0.3, 0, -0.05), V(0, 0, -0.25));
    drop(3, rest, 0, V(0, 0, 0), V(0, 0, 0));
    drop(4, radius + 0.005, -0.5, V(0.3, 0.1, 0.05), V(0.4, -0.3, 0.5));
    drop(5, radius + 0.005, -0.5, V(0.3, 0.1, 0.05), V(0.4, -0.3, 0.5), true);
    drop(6, rest, 0, V(0.3, 0.1, 0), V(0, 0, 0.5));
    drop(7, rest, 0, V(0.3, 0.1, 0), V(0, 0, 0.5), true);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O2 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" \
    -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" "$tmp/feeder.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/feeder"
"$tmp/feeder" > "$out/core-feeder.csv"
