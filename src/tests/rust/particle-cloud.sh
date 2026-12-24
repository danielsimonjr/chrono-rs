#!/usr/bin/env bash
# Usage: bash src/tests/rust/particle-cloud.sh BUILD OUT (shared Chrono_core)
# ChParticleCloud of spheres (radius 0.1 m) in a ChSystemSMC with the Hooke law of ChContactForcePhysicalSMC, the
# default timestepper and solver, step 1e-3 s, 300 steps, gravity -9.81 m/s^2 along z, over a fixed 4 x 4 x 1 m box
# whose top face is z = 0. Bullet finds the pairs within an envelope of 0.01 m (margin 0); a narrowphase callback
# replaces its single-precision witnesses by the exact sphere-plane and sphere-sphere values in double.
# Materials: floor kn 3e4, kt 1.2e4, gn 30, gt 12, mu 0.5; particles kn 1e4, kt 8e3, gn 10, gt 8, mu 0.4.
# Scenes:
#   0 three particles (mass 0.2 kg, inertia 2e-3 kg m^2): one dropped spinning, two sliding toward each other.
#   1 two particles in the air with inertia products (XX 2e-3, 3e-3, 4e-3, XY 4e-4, -2e-4, 3e-4), a user force and
#     torque on the first, SetLimitSpeed with max linear speed 1.5 m/s and max angular speed 6 rad/s.
#   2 a fixed cloud (SetFixed) of one particle 0.05 m above the floor, out of the envelope, and a cloud without
#     collision (default) that falls through the floor; the fixed particle keeps its pose and speeds.
#   3 one particle added with a pose, then ResizeNparticles(3), which recreates every particle at rest at the
#     origin (rows of step -2), the particles of scene 0 placed by SetParticlePositions (double), ForceToRest at
#     step 150 and SetMass(0.3) with SetInertiaXX(3e-3) at step 200.
# Rows (headerless, 17 significant digits): scene, step, particle, position (3), rotation (w, x, y, z), velocity
# (3), angular velocity in world axes (3); then for each scene one row: scene, -1, GetNumParticles,
# GetNumCoordsPosLevel, GetNumCoordsVelLevel, IsActive, IsCollisionEnabled, GetMass, GetInertiaXX (3),
# GetInertiaXY (3), GetMaxLinVel, GetMaxAngVel, GetSleepTime, GetSleepMinLinVel, GetSleepMinAngVel.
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
cat > "$tmp/cloud.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <vector>
#include "chrono/collision/ChCollisionSystem.h"
#include "chrono/collision/ChCollisionShapeSphere.h"
#include "chrono/physics/ChContactForcePhysicalSMC.h"
#include "chrono/physics/ChParticleCloud.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/utils/ChUtilsCreators.h"
using namespace chrono;
using V = ChVector3d;
constexpr double dt = 1e-3;
constexpr double radius = 0.1;

// Exact witnesses: the floor top is z = 0; spheres of one radius.
struct Exact : ChCollisionSystem::NarrowphaseCallback {
    ChBody* floor = nullptr;
    bool OnNarrowphase(ChCollisionInfo& c) override {
        auto* a = c.modelA->GetContactable();
        auto* b = c.modelB->GetContactable();
        auto center = [](ChContactable* x) { return x->GetCollisionModelFrame().GetPos(); };
        if (a == floor || b == floor) {
            const bool sphere_is_b = a == floor;
            const V p = center(sphere_is_b ? b : a);
            const V on_sphere(p.x(), p.y(), p.z() - radius), on_floor(p.x(), p.y(), 0);
            c.vN = sphere_is_b ? V(0, 0, 1) : V(0, 0, -1);
            c.vpA = sphere_is_b ? on_floor : on_sphere;
            c.vpB = sphere_is_b ? on_sphere : on_floor;
            c.distance = p.z() - radius;
            c.eff_radius = radius;
            return true;
        }
        const V pa = center(a), pb = center(b);
        const V d = pb - pa;
        const double length = d.Length();
        const V n = d / length;
        c.vN = n;
        c.vpA = pa + n * radius;
        c.vpB = pb - n * radius;
        c.distance = length - 2 * radius;
        c.eff_radius = radius / 2;
        return true;
    }
};

std::shared_ptr<ChContactMaterialSMC> Material(float kn, float kt, float gn, float gt, float mu) {
    auto m = chrono_types::make_shared<ChContactMaterialSMC>();
    m->SetKn(kn);
    m->SetKt(kt);
    m->SetGn(gn);
    m->SetGt(gt);
    m->SetFriction(mu);
    return m;
}

void Print(int scene, int step, const std::vector<std::shared_ptr<ChParticleCloud>>& clouds) {
    int index = 0;
    for (auto& cloud : clouds) {
        for (unsigned int i = 0; i < cloud->GetNumParticles(); i++, index++) {
            auto& p = cloud->Particle(i);
            const V x = p.GetPos(), v = p.GetPosDt(), w = p.GetAngVelParent();
            const auto& q = p.GetRot();
            std::cout << scene << ',' << step << ',' << index << ',' << x.x() << ',' << x.y() << ',' << x.z() << ','
                      << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3() << ',' << v.x() << ',' << v.y()
                      << ',' << v.z() << ',' << w.x() << ',' << w.y() << ',' << w.z() << '\n';
        }
    }
}

std::shared_ptr<ChParticleCloud> Cloud(bool collide) {
    auto cloud = chrono_types::make_shared<ChParticleCloud>();
    cloud->SetMass(0.2);
    cloud->SetInertiaXX(V(2e-3, 2e-3, 2e-3));
    cloud->AddCollisionShape(chrono_types::make_shared<ChCollisionShapeSphere>(Material(1e4f, 8e3f, 10, 8, 0.4f), radius));
    cloud->EnableCollision(collide);
    return cloud;
}

void Set(ChParticleBase& p, V x, V v, V w) {
    p.SetPos(x);
    p.SetRot(QUNIT);
    p.SetPosDt(v);
    p.SetAngVelParent(w);
}

void run(int scene) {
    ChSystemSMC sys;
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    ChCollisionModel::SetDefaultSuggestedEnvelope(0.01);
    ChCollisionModel::SetDefaultSuggestedMargin(0);
    sys.SetContactForceTorqueAlgorithm(
        std::make_unique<ChContactForcePhysicalSMC>(ChContactForcePhysicalSMC::Law::Hooke));
    sys.SetGravitationalAcceleration(V(0, 0, -9.81));
    auto floor = chrono_types::make_shared<ChBody>();
    floor->SetFixed(true);
    floor->SetPos(V(0, 0, -0.5));
    floor->EnableCollision(true);
    utils::AddBoxGeometry(floor.get(), Material(3e4f, 1.2e4f, 30, 12, 0.5f), V(4, 4, 1), VNULL, QUNIT, false);
    sys.AddBody(floor);
    std::vector<std::shared_ptr<ChParticleCloud>> clouds;
    if (scene == 0 || scene == 3) {
        auto cloud = Cloud(true);
        if (scene == 0) {
            for (int i = 0; i < 3; i++)
                cloud->AddParticle();
        } else {
            cloud->AddParticle(ChCoordsys<>(V(0.3, 0.2, 0.5), QuatFromAngleX(0.4)));
            cloud->Particle(0).SetPosDt(V(1, 2, 3));
            cloud->ResizeNparticles(3);
            clouds.push_back(cloud);
            Print(scene, -2, clouds);
            clouds.clear();
            const double positions[9] = {0, 0, 0.15, 1, 0, radius - 1e-3, 1.3, 0.001, radius - 1e-3};
            cloud->SetParticlePositions(positions, 3);
        }
        Set(cloud->Particle(0), scene == 0 ? V(0, 0, 0.15) : cloud->Particle(0).GetPos(), V(0.2, 0, -0.5), V(3, 1, 0));
        Set(cloud->Particle(1), scene == 0 ? V(1, 0, radius - 1e-3) : cloud->Particle(1).GetPos(), V(1, 0, 0), VNULL);
        Set(cloud->Particle(2), scene == 0 ? V(1.3, 0.001, radius - 1e-3) : cloud->Particle(2).GetPos(), V(-1, 0, 0), VNULL);
        clouds.push_back(cloud);
    } else if (scene == 1) {
        auto cloud = Cloud(true);
        cloud->SetInertiaXX(V(2e-3, 3e-3, 4e-3));
        cloud->SetInertiaXY(V(4e-4, -2e-4, 3e-4));
        cloud->SetLimitSpeed(true);
        cloud->SetMaxLinVel(1.5f);
        cloud->SetMaxAngVel(6.f);
        cloud->AddParticle();
        cloud->AddParticle();
        Set(cloud->Particle(0), V(0, 0, 3), V(0.5, 0, 0), V(4, -2, 6));
        Set(cloud->Particle(1), V(1, 0, 3), V(0, 0.3, 0), V(-1, 5, 2));
        auto* first = static_cast<ChParticle*>(&cloud->Particle(0));
        first->UserForce = V(0.3, -0.2, 2.5);
        first->UserTorque = V(0.01, 0.02, -0.03);
        clouds.push_back(cloud);
    } else {
        auto fixed = Cloud(true);
        fixed->SetFixed(true);
        fixed->AddParticle();
        Set(fixed->Particle(0), V(0, 0, radius + 0.05), V(0.4, 0, 0), V(0, 2, 0));
        auto loose = Cloud(false);
        loose->AddParticle();
        Set(loose->Particle(0), V(1, 0, radius + 1e-3), VNULL, VNULL);
        clouds.push_back(fixed);
        clouds.push_back(loose);
    }
    for (auto& cloud : clouds)
        sys.Add(cloud);
    auto exact = chrono_types::make_shared<Exact>();
    exact->floor = floor.get();
    sys.GetCollisionSystem()->RegisterNarrowphaseCallback(exact);
    for (int step = 0; step < 300; ++step) {
        if (scene == 3 && step == 150)
            clouds[0]->ForceToRest();
        if (scene == 3 && step == 200) {
            clouds[0]->SetMass(0.3);
            clouds[0]->SetInertiaXX(V(3e-3, 3e-3, 3e-3));
        }
        if (!sys.DoStepDynamics(dt))
            throw std::runtime_error("step failed");
        Print(scene, step, clouds);
    }
    for (auto& cloud : clouds) {
        const V xx = cloud->GetInertiaXX(), xy = cloud->GetInertiaXY();
        std::cout << scene << ",-1," << cloud->GetNumParticles() << ',' << cloud->GetNumCoordsPosLevel() << ','
                  << cloud->GetNumCoordsVelLevel() << ',' << cloud->IsActive() << ',' << cloud->IsCollisionEnabled()
                  << ',' << cloud->GetMass() << ',' << xx.x() << ',' << xx.y() << ',' << xx.z() << ',' << xy.x()
                  << ',' << xy.y() << ',' << xy.z() << ',' << cloud->GetMaxLinVel() << ',' << cloud->GetMaxAngVel()
                  << ',' << cloud->GetSleepTime() << ',' << cloud->GetSleepMinLinVel() << ','
                  << cloud->GetSleepMinAngVel() << '\n';
    }
}

int main() {
    std::cout << std::setprecision(17);
    for (int scene = 0; scene < 4; ++scene)
        run(scene);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O2 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" \
    -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" "$tmp/cloud.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/cloud"
"$tmp/cloud" > "$out/cpp.csv"
