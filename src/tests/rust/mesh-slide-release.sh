#!/usr/bin/env bash
# bash mesh-slide-release.sh BUILD OUT (Chrono_core shared build, default float Bullet)
# CSV: NSC flag, reverse order, sweep, dt, step, time, contact count, moving body
# position, rotation (wxyz), velocity, angular velocity in world axes, followed by
# world force and torque at the updated body center for the mover then the support.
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
tmp=$(mktemp -d "${TMPDIR:-/tmp}/mesh-slide-release.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/collision/ChCollisionShapeTriangleMesh.h"
#include "chrono/geometry/ChTriangleMeshConnected.h"
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChSystemSMC.h"

#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>

using namespace chrono;

void run(bool nsc, bool reverse, double sweep, double dt) {
    std::unique_ptr<ChSystem> system;
    std::shared_ptr<ChContactMaterial> material;
    if (nsc) {
        system = std::make_unique<ChSystemNSC>();
        system->SetMaxPenetrationRecoverySpeed(0.2);
        system->SetSolverType(ChSolver::Type::BARZILAIBORWEIN);
        auto solver = system->GetSolver()->AsIterative();
        solver->EnableDiagonalPreconditioner(false);
        solver->SetMaxIterations(300);
        solver->SetTolerance(1e-11);
        material = std::make_shared<ChContactMaterialNSC>();
        material->SetFriction(0.25f);
        material->SetRestitution(0);
    } else {
        system = std::make_unique<ChSystemSMC>();
        material = std::make_shared<ChContactMaterialSMC>();
    }
    system->SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    system->SetGravitationalAcceleration(VNULL);

    auto make_body = [&](bool fixed) {
        auto body = std::make_shared<ChBody>();
        body->SetFixed(fixed);
        body->SetMass(fixed ? 1 : 3);
        body->SetInertiaXX({1, 1, 1});
        auto mesh = std::make_shared<ChTriangleMeshConnected>();
        if (fixed) {
            mesh->AddTriangle({-2, -2, 0}, {2, -2, 0}, {0, 2, 0});
        } else {
            mesh->AddTriangle({0.0625, 0, 0}, {-0.2, 0.2, 0.25}, {0.2, 0.2, 0.25});
            body->SetPos({0, 0, 2 * sweep - 1.0 / 1024});
            body->SetPosDt({1.25, -0.25, -0.125});
        }
        body->AddCollisionShape(std::make_shared<ChCollisionShapeTriangleMesh>(material, mesh, fixed, false, sweep));
        body->GetCollisionModel()->SetEnvelope(0);
        body->EnableCollision(true);
        return body;
    };
    auto floor = make_body(true);
    auto tip = make_body(false);
    system->AddBody(reverse ? tip : floor);
    system->AddBody(reverse ? floor : tip);
    auto xyz = [](const ChVector3d& v) { std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z(); };
    for (int step = 1; step <= 8; ++step) {
        if (step == 5) {
            auto velocity = tip->GetPosDt();
            velocity.z() = 1;
            tip->SetPosDt(velocity);
        }
        if (!system->DoStepDynamics(dt))
            throw std::runtime_error("Dynamics step failed");
        std::cout << nsc << ',' << reverse << ',' << sweep << ',' << dt << ',' << step << ',' << system->GetChTime()
                  << ',' << system->GetNumContacts();
        xyz(tip->GetPos());
        auto q = tip->GetRot();
        std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
        xyz(tip->GetPosDt());
        xyz(tip->GetAngVelParent());
        for (const auto& body : {tip, floor}) {
            xyz(body->GetContactForce());
            xyz(body->GetContactTorque());
        }
        std::cout << '\n';
    }
}

int main() {
    std::cout << std::setprecision(17);
    for (bool nsc : {false, true})
        for (bool reverse : {false, true})
            for (double sweep : {1.0 / 64, 1.0 / 32})
                for (double dt : {1.0 / 512, 1.0 / 1024})
                    run(nsc, reverse, sweep, dt);
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$build" -isystem "$eigen" \
    "$tmp/reference.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/mesh-slide-release.csv"
