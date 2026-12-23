#!/usr/bin/env bash
# Usage: bash src/tests/rust/core-inactive-body.sh BUILD OUT (shared Chrono_core)
# Fixed and sleeping bodies of ChBody against a compiled ChSystem, step 1e-3 s, default timestepper and solver.
# A fixed or asleep body is inactive (ChBody::IsActive): ChAssembly leaves it out of the state, so it keeps its pose
# and the velocities it stores, which ChLinkTSDA and ChContactSMC read. Scenes:
#   0 SMC, no gravity: TSDA (rest 1 m, k 50 N/m, c 4 N s/m) from local (0, 0.2, 0) on a fixed body at the origin with
#     stored velocity (0.5, 0, 0) m/s and spin (0, 0, 1) rad/s to the centre of a free body of 2 kg, inertia
#     (0.1, 0.2, 0.3) kg m^2, at (1.2, 0.2, 0) m. 300 steps.
#   1 SMC with ChContactForcePhysicalSMC (Hooke): a sphere of radius 0.5 m, 1 kg, inertia 0.1 kg m^2, at rest on a
#     fixed 8 x 8 x 1 m box (top face z = 0) whose stored velocity is (1, 0, 0) m/s, overlap 1/2048 m. Floor kn 3e4,
#     kt 1.2e4, gn 30, gt 12, mu 0.5; sphere kn 1e4, kt 8e3, gn 10, gt 8, mu 0.4. 300 steps.
#   2 NSC, same bodies with friction 0.4 and the default restitution 0.4f on both, minimum bounce speed 0.15 m/s
#     (ChSystemNSC::SetMinBounceSpeed; the container leaves it uninitialized): the solver ignores the stored velocity.
#     300 steps.
#   3 SMC: a free body of 1 kg at the origin with velocity (1, 0, 2) m/s and spin (0, 0, 1) rad/s under gravity,
#     fixed before step 10 and released before step 20. 300 steps.
#   4 SMC: the same body put to sleep (ChBody::SetSleeping) before step 10 and woken before step 20. 300 steps.
#   5 SMC with sleeping allowed, no gravity: body 0 free at the origin with velocity (0.05, 0.02, 0) m/s and spin
#     (0, 0, 0.01) rad/s falls asleep after 0.6 s; body 2 at (0, 2, 0) with velocity (0.05, 0, 0) m/s hangs by a
#     TSDA (rest 1 m, k 0, c 0.5 N s/m) from the fixed body 1 at (0, 3, 0) and stays awake, as the fixed body is
#     neither asleep nor a candidate. 800 steps.
#   6 SMC with sleeping allowed, no gravity: body 0 asleep at the origin is woken through a TSDA (rest 1 m, k 10 N/m,
#     c 1 N s/m) by body 1 at (1, 0, 0) moving at (0.5, 0, 0) m/s. 300 steps.
#   7 Scene 1 with sleeping allowed and the floor at rest: the sphere settles and falls asleep on the fixed floor, a
#     contact that does not keep it awake; the pair of two inactive bodies leaves the contact container. 800 steps.
# Bodies of 1 kg and unit inertia unless stated. Columns: scene, step, body, asleep, position (3), rotation (w, x,
# y, z), velocity (3), angular velocity in world axes (3), acceleration (3), angular acceleration in world axes (3).
# An inactive body keeps the acceleration of its last active step. SI units, no header, 17 significant digits.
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
cat > "$tmp/inactive.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <vector>
#include "chrono/collision/ChCollisionSystem.h"
#include "chrono/physics/ChContactForcePhysicalSMC.h"
#include "chrono/physics/ChLinkTSDA.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChSystemSMC.h"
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

std::shared_ptr<ChBody> body(ChSystem& sys, V pos, V vel, V spin) {
    auto b = chrono_types::make_shared<ChBody>();
    b->SetMass(1);
    b->SetInertiaXX(V(1, 1, 1));
    b->SetPos(pos);
    b->SetPosDt(vel);
    b->SetAngVelParent(spin);
    sys.AddBody(b);
    return b;
}

void spring(ChSystem& sys, std::shared_ptr<ChBody> a, std::shared_ptr<ChBody> b, V local_a, double k, double c) {
    auto s = chrono_types::make_shared<ChLinkTSDA>();
    s->Initialize(a, b, true, local_a, VNULL);
    s->SetRestLength(1);
    s->SetSpringCoefficient(k);
    s->SetDampingCoefficient(c);
    sys.AddLink(s);
}

void print(int scene, int step, int id, const ChBody& b) {
    const V p = b.GetPos(), v = b.GetPosDt(), w = b.GetAngVelParent(), a = b.GetPosDt2(), aw = b.GetAngAccParent();
    const auto& q = b.GetRot();
    std::cout << scene << ',' << step << ',' << id << ',' << b.IsSleeping() << ',' << p.x() << ',' << p.y() << ','
              << p.z() << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3() << ',' << v.x() << ','
              << v.y() << ',' << v.z() << ',' << w.x() << ',' << w.y() << ',' << w.z() << ',' << a.x() << ','
              << a.y() << ',' << a.z() << ',' << aw.x() << ',' << aw.y() << ',' << aw.z() << '\n';
}

void contact(int scene) {
    std::unique_ptr<ChSystem> sys;
    std::shared_ptr<ChContactMaterial> floor_material, sphere_material;
    if (scene != 2) {
        auto smc = std::make_unique<ChSystemSMC>();
        smc->SetContactForceTorqueAlgorithm(
            std::make_unique<ChContactForcePhysicalSMC>(ChContactForcePhysicalSMC::Law::Hooke));
        auto material = [](float kn, float kt, float gn, float gt, float mu) {
            auto m = chrono_types::make_shared<ChContactMaterialSMC>();
            m->SetKn(kn);
            m->SetKt(kt);
            m->SetGn(gn);
            m->SetGt(gt);
            m->SetFriction(mu);
            return m;
        };
        floor_material = material(3e4f, 1.2e4f, 30, 12, 0.5f);
        sphere_material = material(1e4f, 8e3f, 10, 8, 0.4f);
        sys = std::move(smc);
    } else {
        auto nsc = std::make_unique<ChSystemNSC>();
        nsc->SetMinBounceSpeed(0.15);
        sys = std::move(nsc);
        auto m = chrono_types::make_shared<ChContactMaterialNSC>();
        m->SetFriction(0.4f);
        floor_material = sphere_material = m;
    }
    sys->SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    ChCollisionModel::SetDefaultSuggestedEnvelope(0.01);
    ChCollisionModel::SetDefaultSuggestedMargin(0);
    sys->SetGravitationalAcceleration(V(0, 0, -9.81));
    sys->SetSleepingAllowed(scene == 7);
    auto floor = chrono_types::make_shared<ChBody>();
    floor->SetFixed(true);
    floor->SetPos(V(0, 0, -0.5));
    floor->SetPosDt(scene == 7 ? VNULL : V(1, 0, 0));
    floor->EnableCollision(true);
    utils::AddBoxGeometry(floor.get(), floor_material, V(8, 8, 1), VNULL, QUNIT, false);
    sys->AddBody(floor);
    auto b = chrono_types::make_shared<ChBody>();
    b->SetMass(1);
    b->SetInertiaXX(V(0.1, 0.1, 0.1));
    b->SetPos(V(0, 0, radius - 1. / 2048));
    b->EnableCollision(true);
    utils::AddSphereGeometry(b.get(), sphere_material, radius, VNULL, QUNIT, false);
    sys->AddBody(b);
    auto exact = chrono_types::make_shared<Exact>();
    exact->sphere = b.get();
    sys->GetCollisionSystem()->RegisterNarrowphaseCallback(exact);
    for (int step = 0; step < (scene == 7 ? 800 : 300); ++step) {
        exact->calls = 0;
        if (!sys->DoStepDynamics(dt))
            throw std::runtime_error("step failed");
        print(scene, step, 1, *b);
    }
}

void free_bodies(int scene) {
    ChSystemSMC sys;
    std::vector<std::shared_ptr<ChBody>> shown;
    std::shared_ptr<ChBody> toggled;
    int steps = 300;
    if (scene == 0) {
        sys.SetGravitationalAcceleration(VNULL);
        auto anchor = body(sys, VNULL, V(0.5, 0, 0), V(0, 0, 1));
        anchor->SetFixed(true);
        auto b = body(sys, V(1.2, 0.2, 0), VNULL, VNULL);
        b->SetMass(2);
        b->SetInertiaXX(V(0.1, 0.2, 0.3));
        spring(sys, anchor, b, V(0, 0.2, 0), 50, 4);
        shown = {anchor, b};
    } else if (scene == 3 || scene == 4) {
        sys.SetGravitationalAcceleration(V(0, 0, -9.81));
        toggled = body(sys, VNULL, V(1, 0, 2), V(0, 0, 1));
        shown = {toggled};
    } else if (scene == 5) {
        sys.SetGravitationalAcceleration(VNULL);
        sys.SetSleepingAllowed(true);
        auto slow = body(sys, VNULL, V(0.05, 0.02, 0), V(0, 0, 0.01));
        auto ground = body(sys, V(0, 3, 0), VNULL, VNULL);
        ground->SetFixed(true);
        auto hanging = body(sys, V(0, 2, 0), V(0.05, 0, 0), VNULL);
        spring(sys, ground, hanging, VNULL, 0, 0.5);
        shown = {slow, ground, hanging};
        steps = 800;
    } else {
        sys.SetGravitationalAcceleration(VNULL);
        sys.SetSleepingAllowed(true);
        auto asleep = body(sys, VNULL, VNULL, VNULL);
        asleep->SetSleeping(true);
        auto mover = body(sys, V(1, 0, 0), V(0.5, 0, 0), VNULL);
        spring(sys, asleep, mover, VNULL, 10, 1);
        shown = {asleep, mover};
    }
    for (int step = 0; step < steps; ++step) {
        if (toggled && (step == 10 || step == 20)) {
            if (scene == 3)
                toggled->SetFixed(step == 10);
            else
                toggled->SetSleeping(step == 10);
        }
        if (!sys.DoStepDynamics(dt))
            throw std::runtime_error("step failed");
        for (size_t id = 0; id < shown.size(); ++id)
            if (!shown[id]->IsFixed())
                print(scene, step, int(id), *shown[id]);
    }
}

int main() {
    std::cout << std::setprecision(17);
    free_bodies(0);
    contact(1);
    contact(2);
    for (int scene = 3; scene < 7; ++scene)
        free_bodies(scene);
    contact(7);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O2 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" \
    -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" "$tmp/inactive.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/inactive"
"$tmp/inactive" > "$out/core-inactive-body.csv"
