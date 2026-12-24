#!/usr/bin/env bash
# Usage: bash src/tests/rust/conveyor.sh BUILD OUT (shared Chrono_core)
# ChConveyor in a ChSystemSMC with the Hooke law of ChContactForcePhysicalSMC, the default timestepper and solver,
# step 1e-3 s, 400 steps, gravity -9.81 m/s^2 along z. The conveyor box is 2 m long (x), 0.1 m thick (y) and 0.5 m
# wide (z) in its frame; the truss is fixed at the origin and turned by Rx(pi/2) so that the belt (truss y) faces
# world z, then by a yaw about world z, so the top face is z = 0.05. The plate shape is replaced by a box of the same size with an SMC
# material (kn 3e4, kt 1.2e4, gn 30, gt 12, mu 0.5): the NSC material that ChConveyor gives it makes every SMC
# contact return early, and SetMaterialSurface does not reach the shape. Two body spheres of radius 0.05 m, mass
# 0.2 kg and inertia 2e-3 kg m^2 (kn 1e4, kt 8e3, gn 10, gt 8, mu 0.4): one resting on the belt, one dropped with
# spin. ChConveyor never sets the state offsets of its plate, so the contact reaction on the plate goes to offset 0:
# a free body without collision, added first and not printed, takes it. The truss sits at the origin, as
# ChConveyor::Update adds the truss position to the belt velocity (it transforms (speed, 0, 0) as a point).
# Bullet finds the pairs within an envelope of 0.01 m (margin 0); a narrowphase callback replaces its witnesses by
# the exact sphere-plane values in double.
# Scenes:
#   0 yaw 0.3 rad, SetPos, SetRot, speed 0.5 m/s, changed by SetConveyorSpeed to -0.3 m/s at step 200.
# The plate takes the truss pose and the belt speed in ChConveyor::Update only, so the system is updated before the
# first step (else the first collision pass sees the plate at the origin) and after the change of speed (else the
# first step at the new speed still runs with the old plate velocity).
#   1 yaw -0.7 rad, SetCoordsys(position, rotation), speed 1.2 m/s.
# Rows (headerless, 17 significant digits): scene, step, item (0 and 1 the spheres, 2 the plate), position (3),
# rotation (w, x, y, z), velocity (3), angular velocity in world axes (3); then for each scene one row: scene, -1,
# GetConveyorSpeed, IsFixed, GetNumCoordsPosLevel, GetNumCoordsVelLevel, GetNumConstraintsBilateral,
# IsCollisionEnabled, GetPos (3), GetRot (4), truss mass, plate mass.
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
cat > "$tmp/conveyor.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
#include "chrono/collision/ChCollisionShapeBox.h"
#include "chrono/collision/ChCollisionShapeSphere.h"
#include "chrono/collision/ChCollisionSystem.h"
#include "chrono/physics/ChContactForcePhysicalSMC.h"
#include "chrono/physics/ChConveyor.h"
#include "chrono/physics/ChSystemSMC.h"
using namespace chrono;
using V = ChVector3d;
constexpr double dt = 1e-3;
constexpr double radius = 0.05;
constexpr double top = 0.05;

// Exact witnesses: the belt top is z = 0.05.
struct Exact : ChCollisionSystem::NarrowphaseCallback {
    ChBody* plate = nullptr;
    bool OnNarrowphase(ChCollisionInfo& c) override {
        auto* a = c.modelA->GetContactable();
        auto* b = c.modelB->GetContactable();
        if (a != plate && b != plate)
            return false;
        const bool sphere_is_b = a == plate;
        const V p = (sphere_is_b ? b : a)->GetCollisionModelFrame().GetPos();
        const V on_sphere(p.x(), p.y(), p.z() - radius), on_plate(p.x(), p.y(), top);
        c.vN = sphere_is_b ? V(0, 0, 1) : V(0, 0, -1);
        c.vpA = sphere_is_b ? on_plate : on_sphere;
        c.vpB = sphere_is_b ? on_sphere : on_plate;
        c.distance = p.z() - radius - top;
        c.eff_radius = radius;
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

void Print(int scene, int step, int item, ChFrameMoving<>& b) {
    const V x = b.GetPos(), v = b.GetPosDt(), w = b.GetAngVelParent();
    const auto& q = b.GetRot();
    std::cout << scene << ',' << step << ',' << item << ',' << x.x() << ',' << x.y() << ',' << x.z() << ',' << q.e0()
              << ',' << q.e1() << ',' << q.e2() << ',' << q.e3() << ',' << v.x() << ',' << v.y() << ',' << v.z()
              << ',' << w.x() << ',' << w.y() << ',' << w.z() << '\n';
}

void run(int scene) {
    ChSystemSMC sys;
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    ChCollisionModel::SetDefaultSuggestedEnvelope(0.01);
    ChCollisionModel::SetDefaultSuggestedMargin(0);
    sys.SetContactForceTorqueAlgorithm(
        std::make_unique<ChContactForcePhysicalSMC>(ChContactForcePhysicalSMC::Law::Hooke));
    sys.SetGravitationalAcceleration(V(0, 0, -9.81));
    auto conveyor = chrono_types::make_shared<ChConveyor>(2, 0.1, 0.5);
    conveyor->SetFixed(true);
    auto plate = conveyor->GetPlate();
    plate->GetCollisionModel()->Clear();
    plate->GetCollisionModel()->AddShape(
        chrono_types::make_shared<ChCollisionShapeBox>(Material(3e4f, 1.2e4f, 30, 12, 0.5f), 2, 0.1, 0.5));
    const double yaw = scene == 0 ? 0.3 : -0.7;
    const ChQuaterniond rot = QuatFromAngleZ(yaw) * QuatFromAngleX(CH_PI_2);
    const V pos(0, 0, 0);
    if (scene == 0) {
        conveyor->SetPos(pos);
        conveyor->SetRot(rot);
        conveyor->SetConveyorSpeed(0.5);
    } else {
        conveyor->SetCoordsys(pos, rot);
        conveyor->SetConveyorSpeed(1.2);
    }
    sys.Add(conveyor);
    auto sentinel = chrono_types::make_shared<ChBody>();
    sentinel->SetPos(V(0, 0, 10));
    sys.AddBody(sentinel);
    std::shared_ptr<ChBody> spheres[2];
    for (int i = 0; i < 2; i++) {
        auto s = chrono_types::make_shared<ChBody>();
        s->SetMass(0.2);
        s->SetInertiaXX(V(2e-3, 2e-3, 2e-3));
        s->AddCollisionShape(chrono_types::make_shared<ChCollisionShapeSphere>(Material(1e4f, 8e3f, 10, 8, 0.4f), radius));
        s->EnableCollision(true);
        sys.AddBody(s);
        spheres[i] = s;
    }
    spheres[0]->SetPos(V(0.1, -0.2, top + radius - 1e-3));
    spheres[1]->SetPos(V(0.3, -0.1, top + 0.08));
    spheres[1]->SetPosDt(V(0, 0.1, -0.3));
    spheres[1]->SetAngVelParent(V(2, -1, 4));
    auto exact = chrono_types::make_shared<Exact>();
    exact->plate = plate;
    sys.GetCollisionSystem()->RegisterNarrowphaseCallback(exact);
    sys.Update();
    for (int step = 0; step < 400; ++step) {
        if (scene == 0 && step == 200) {
            conveyor->SetConveyorSpeed(-0.3);
            sys.Update();
        }
        if (!sys.DoStepDynamics(dt))
            throw std::runtime_error("step failed");
        Print(scene, step, 0, *spheres[0]);
        Print(scene, step, 1, *spheres[1]);
        Print(scene, step, 2, *plate);
    }
    const V p = conveyor->GetPos();
    const auto& q = conveyor->GetRot();
    std::cout << scene << ",-1," << conveyor->GetConveyorSpeed() << ',' << conveyor->IsFixed() << ','
              << conveyor->GetNumCoordsPosLevel() << ',' << conveyor->GetNumCoordsVelLevel() << ','
              << conveyor->GetNumConstraintsBilateral() << ',' << conveyor->IsCollisionEnabled() << ',' << p.x() << ','
              << p.y() << ',' << p.z() << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3() << ','
              << conveyor->GetTruss()->GetMass() << ',' << plate->GetMass() << '\n';
}

int main() {
    std::cout << std::setprecision(17);
    for (int scene = 0; scene < 2; ++scene)
        run(scene);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O2 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" \
    -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" "$tmp/conveyor.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/conveyor"
"$tmp/conveyor" > "$out/cpp.csv"
