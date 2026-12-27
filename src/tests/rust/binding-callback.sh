#!/usr/bin/env bash
# bash binding-callback.sh BUILD OUT. A ball without a collision shape that a ChSystem::CustomCollisionCallback keeps
# above the plane z = 0 of a fixed body: below 0.03 m of distance the callback adds one contact with the default NSC
# materials. ChSolverPSOR with 300 iterations and the tolerance 5e-8, 300 steps of 0.002 s (the C++ spin about z,
# a constant of 3 rad/s, drifts by 4e-14 for each step), a row for each 5 steps and the start:
# time, position, quaternion (w x y z), velocity, angular velocity in world axes, contacts of the last step.
set -euo pipefail
build=$(realpath "${1:?Provide the shared Chrono_core build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/binding-callback.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/collision/ChCollisionInfo.h"
#include "chrono/physics/ChContactMaterialNSC.h"
#include "chrono/physics/ChSystemNSC.h"
#include <iomanip>
#include <iostream>
#include <stdexcept>

using namespace chrono;

struct Plane : ChSystem::CustomCollisionCallback {
    std::shared_ptr<ChBody> ground, ball;
    std::shared_ptr<ChContactMaterialNSC> material = chrono_types::make_shared<ChContactMaterialNSC>();
    ChCollisionModel a, b;
    Plane(std::shared_ptr<ChBody> ground, std::shared_ptr<ChBody> ball) : ground(ground), ball(ball) {
        a.SetContactable(ground.get());
        b.SetContactable(ball.get());
    }
    void OnCustomCollision(ChSystem* sys) override {
        const auto p = ball->GetPos();
        ChCollisionInfo info;
        info.distance = p.z() - 0.25;
        if (info.distance >= 0.03)
            return;
        info.modelA = &a;
        info.modelB = &b;
        info.vN = ChVector3d(0, 0, 1);
        info.vpA = ChVector3d(p.x(), p.y(), 0);
        info.vpB = ChVector3d(p.x(), p.y(), info.distance);
        sys->GetContactContainer()->AddContact(info, material, material);
    }
};

int main() {
    std::cout << std::setprecision(17);
    ChSystemNSC sys;
    sys.SetGravitationalAcceleration({0, 0, -9.81});
    // ChContactContainerNSC leaves its bounce speed without a value; its header gives the default 0.15 m/s.
    sys.SetMinBounceSpeed(0.15);
    // ComputeCollisions runs no callback without a collision system.
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    sys.SetSolverType(ChSolver::Type::PSOR);
    sys.GetSolver()->AsIterative()->SetMaxIterations(300);
    sys.GetSolver()->AsIterative()->SetTolerance(5e-8);
    auto ground = chrono_types::make_shared<ChBody>();
    ground->SetFixed(true);
    sys.AddBody(ground);
    auto ball = chrono_types::make_shared<ChBody>();
    ball->SetMass(2);
    ball->SetInertiaXX({0.05, 0.05, 0.05});
    ball->SetPos({0.1, -0.2, 0.6});
    ball->SetPosDt({1, 0.3, 0});
    ball->SetAngVelParent({1, -2, 3});
    sys.AddBody(ball);
    sys.RegisterCustomCollisionCallback(chrono_types::make_shared<Plane>(ground, ball));
    for (int i = 0; i <= 300; ++i) {
        if (i && !sys.DoStepDynamics(0.002))
            throw std::runtime_error("Step failed");
        if (i % 5)
            continue;
        const auto p = ball->GetPos(), v = ball->GetPosDt(), w = ball->GetAngVelParent();
        const auto q = ball->GetRot();
        std::cout << sys.GetChTime();
        for (double x : {p.x(), p.y(), p.z(), q.e0(), q.e1(), q.e2(), q.e3(), v.x(), v.y(), v.z(), w.x(), w.y(), w.z()})
            std::cout << ',' << x;
        std::cout << ',' << sys.GetNumContacts() << '\n';
    }
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$build" -isystem "$eigen" \
    "$tmp/reference.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/binding-callback.csv"
