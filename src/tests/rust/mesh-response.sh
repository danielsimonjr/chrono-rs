#!/usr/bin/env bash
# bash mesh-response.sh BUILD OUT (Chrono_core shared build, default float Bullet)
# Equal free masses. The tip's initial axial spin leaves its height unchanged,
# so the exact time to the plate is (z0 - 1/8) / 4. Schedule the ordinary
# NSC solver independently of the Rust geometry query, then sample at 1024 Hz.
# Rows: center height, spin flag, reverse insertion, time to impact (-1 miss),
# steps, loaded steps, impulse on tip xyz, then plate and tip states
# (position, orientation wxyz, velocity, world angular velocity).
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
if [[ $(setting CH_USE_BULLET_DOUBLE) != OFF ]]; then
    echo 'Use a build with CH_USE_BULLET_DOUBLE=OFF' >&2
    exit 1
fi
tmp=$(mktemp -d "${TMPDIR:-/tmp}/mesh-response.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/collision/ChCollisionShapeTriangleMesh.h"
#include "chrono/geometry/ChTriangleMeshConnected.h"
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChSystemNSC.h"

#include <algorithm>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>

using namespace chrono;

void xyz(const ChVector3d& v) {
    std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
}

void run(double z, bool spin, bool reverse) {
    constexpr double sweep = 1. / 16, horizon = 1. / 8, h = 1. / 1024;
    ChSystemNSC sys;
    sys.SetMaxPenetrationRecoverySpeed(0);
    sys.SetSolverType(ChSolver::Type::BARZILAIBORWEIN);
    auto solver = sys.GetSolver()->AsIterative();
    solver->EnableDiagonalPreconditioner(false);
    solver->SetMaxIterations(300);
    solver->SetTolerance(1e-11);
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    sys.SetGravitationalAcceleration(VNULL);
    auto material = std::make_shared<ChContactMaterialNSC>();
    material->SetFriction(0);
    material->SetRestitution(0.5f);

    auto make_body = [&](bool lower) {
        auto body = std::make_shared<ChBody>();
        body->SetMass(2);
        body->SetInertiaXX({2, 2, 2});
        auto mesh = std::make_shared<ChTriangleMeshConnected>();
        if (lower) {
            mesh->GetCoordsVertices() = {{-2, -2, 0}, {2, -2, 0}, {0, 2, 0}};
            body->SetPosDt({0, 0, 1});
        } else {
            mesh->GetCoordsVertices() = {{spin ? 0.25 : 0., 0, 0}, {-0.25, 0.25, 0.25}, {0.25, 0.25, 0.25}};
            body->SetPos({0, 0, z});
            body->SetPosDt({0, 0, -3});
            body->SetAngVelParent({0, 0, spin ? 2. : 0.});
        }
        mesh->GetIndicesVertices() = {{0, 1, 2}};
        body->AddCollisionShape(std::make_shared<ChCollisionShapeTriangleMesh>(material, mesh, false, false, sweep));
        body->GetCollisionModel()->SetEnvelope(0);
        body->EnableCollision(true);
        return body;
    };
    auto plate = make_body(true), tip = make_body(false);
    sys.AddBody(reverse ? tip : plate);
    sys.AddBody(reverse ? plate : tip);
    ChVector3d impulse = VNULL;
    int steps = 0, loaded = 0;
    auto advance = [&](double dt) {
        if (!sys.DoStepDynamics(dt))
            throw std::runtime_error("Dynamics step failed");
        ++steps;
        auto j = tip->GetContactForce() * dt;
        impulse += j;
        if (j.Length() > 1e-12)
            ++loaded;
    };
    const double arrival = std::max(0., (z - 2 * sweep) / 4);
    if (arrival > 0)
        advance(std::min(horizon, arrival));
    while (sys.GetChTime() < horizon)
        advance(h);
    const bool bounce = arrival <= horizon - 2 * h;
    const double expected = bounce ? 6 / (spin ? 1.0625 : 1.) : 0.;
    if (loaded != int(bounce) || (impulse - ChVector3d(0, 0, expected)).Length() > 1e-6)
        throw std::runtime_error("Unexpected impulse");
    std::cout << z << ',' << spin << ',' << reverse << ',' << (arrival > horizon ? -1 : arrival)
              << ',' << steps << ',' << loaded;
    xyz(impulse);
    for (const auto& body : {plate, tip}) {
        xyz(body->GetPos());
        auto q = body->GetRot();
        std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
        xyz(body->GetPosDt());
        xyz(body->GetAngVelParent());
    }
    std::cout << '\n';
}

int main() {
    std::cout << std::setprecision(17);
    for (double z : {127./1024, .125, .125+1./128, .375, .625-1./128, .625, 1.125})
        for (bool spin : {false, true})
            for (bool reverse : {false, true})
                run(z, spin, reverse);
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$build" -isystem "$eigen" \
    "$tmp/reference.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/mesh-response.csv"
