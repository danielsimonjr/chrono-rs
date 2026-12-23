#!/usr/bin/env bash
# Usage: bash src/tests/rust/smc-physical-step.sh BUILD OUT (shared Chrono_core)
# ChSystemSMC with ChContactForcePhysicalSMC installed by SetContactForceTorqueAlgorithm: a sphere of radius
# 0.5 m and mass 1 kg (inertia 0.1 kg m^2) on a fixed 8 x 8 x 1 m box whose top face is z = 0, step 1e-3 s,
# 400 steps, default timestepper and solver. Composite (default strategy): kn 2e4, kt 1e4, gn 20, gt 10,
# mu 0.4 from floor kn 3e4, kt 1.2e4, gn 30, gt 12, mu 0.5 and sphere kn 1e4, kt 8e3, gn 10, gt 8, mu 0.4.
# Bullet finds the pair within an envelope of 0.01 m; a narrowphase callback replaces its single-precision
# witnesses, normal and distance by the exact sphere-plane values in double, so the table does not carry
# the float rounding of Bullet. Scenes (law, tangential model, slip threshold in m/s):
#   0 Hooke, OneStep, 1e-4: sliding at 2 m/s without spin until it rolls.
#   1 Hertz, OneStep, 1e-4: rolling at 1 m/s under gravity (2, 0, -9.81) m/s^2, viscous friction below the cap.
#   2 Hooke, None, 1e-4: sliding at 1 m/s with backspin -6 rad/s; the sphere turns back and the slip decays.
#   3 Hertz, OneStep, 0.5: sliding at 2 m/s; friction stops once the slip is below the threshold.
#   4 Hooke, OneStep, 1e-4: dropped at (0.3, 0, -1) m/s from 1/256 m above the floor; bounce and separation.
# Columns: scene, step, overlapping contacts, position (3), rotation (w, x, y, z), velocity (3), angular
# velocity in world axes (3). SI units, no header, 17 significant digits.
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
cat > "$tmp/step.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
#include "chrono/collision/ChCollisionSystem.h"
#include "chrono/physics/ChContactForcePhysicalSMC.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/utils/ChUtilsCreators.h"
using namespace chrono;
using V = ChVector3d;
constexpr double dt = 1e-3;
constexpr double radius = 0.5;

// Exact sphere-plane contact for the pairs that Bullet finds: the floor top is z = 0.
struct Exact : ChCollisionSystem::NarrowphaseCallback {
    ChBody* sphere = nullptr;
    int calls = 0, overlapping = 0;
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
        overlapping += c.distance < 0;
        return true;
    }
};

void run(int scene) {
    ChSystemSMC sys;
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    ChCollisionModel::SetDefaultSuggestedEnvelope(0.01);
    ChCollisionModel::SetDefaultSuggestedMargin(0);
    const bool hertz = scene == 1 || scene == 3;
    sys.SetContactForceTorqueAlgorithm(std::make_unique<ChContactForcePhysicalSMC>(
        hertz ? ChContactForcePhysicalSMC::Law::Hertz : ChContactForcePhysicalSMC::Law::Hooke));
    sys.SetTangentialDisplacementModel(scene == 2 ? ChSystemSMC::None : ChSystemSMC::OneStep);
    sys.SetSlipVelocityThreshold(scene == 3 ? 0.5 : 1e-4);
    sys.SetGravitationalAcceleration(scene == 1 ? V(2, 0, -9.81) : V(0, 0, -9.81));
    auto material = [](float kn, float kt, float gn, float gt, float mu) {
        auto m = chrono_types::make_shared<ChContactMaterialSMC>();
        m->SetKn(kn);
        m->SetKt(kt);
        m->SetGn(gn);
        m->SetGt(gt);
        m->SetFriction(mu);
        return m;
    };
    auto floor = chrono_types::make_shared<ChBody>();
    floor->SetFixed(true);
    floor->SetPos(V(0, 0, -0.5));
    floor->EnableCollision(true);
    utils::AddBoxGeometry(floor.get(), material(3e4f, 1.2e4f, 30, 12, 0.5f), V(8, 8, 1), VNULL, QUNIT, false);
    sys.AddBody(floor);
    auto b = chrono_types::make_shared<ChBody>();
    b->SetMass(1);
    b->SetInertiaXX(V(0.1, 0.1, 0.1));
    const double z = scene == 4 ? radius + 1. / 256 : radius - 1. / 2048;
    b->SetPos(V(0, 0, z));
    b->SetRot(QUNIT);
    const V velocity[5] = {V(2, 0, 0), V(1, 0, 0), V(1, 0, 0), V(2, 0, 0), V(0.3, 0, -1)};
    const V spin[5] = {VNULL, V(0, 2, 0), V(0, -6, 0), VNULL, VNULL};
    b->SetPosDt(velocity[scene]);
    b->SetAngVelParent(spin[scene]);
    b->EnableCollision(true);
    utils::AddSphereGeometry(b.get(), material(1e4f, 8e3f, 10, 8, 0.4f), radius, VNULL, QUNIT, false);
    sys.AddBody(b);
    auto exact = chrono_types::make_shared<Exact>();
    exact->sphere = b.get();
    sys.GetCollisionSystem()->RegisterNarrowphaseCallback(exact);
    for (int step = 0; step < 400; ++step) {
        exact->calls = exact->overlapping = 0;
        if (!sys.DoStepDynamics(dt))
            throw std::runtime_error("step failed");
        const V p = b->GetPos(), v = b->GetPosDt(), w = b->GetAngVelParent();
        const auto& q = b->GetRot();
        std::cout << scene << ',' << step << ',' << exact->overlapping << ',' << p.x() << ',' << p.y() << ','
                  << p.z() << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3() << ',' << v.x()
                  << ',' << v.y() << ',' << v.z() << ',' << w.x() << ',' << w.y() << ',' << w.z() << '\n';
    }
}

int main() {
    std::cout << std::setprecision(17);
    for (int scene = 0; scene < 5; ++scene)
        run(scene);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O2 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" \
    -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" "$tmp/step.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/step"
"$tmp/step" > "$out/smc-physical-step.csv"
