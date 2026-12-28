#!/usr/bin/env bash
# An edited angular velocity before free flight and a sliding sphere impact.
# Columns: step, COM position, unnormalized quaternion, world linear and angular
# velocities, tangential speed components at the bottom of the sphere, contacts.
set -euo pipefail
build=$(realpath "${1:?usage: body-spin.sh BUILD OUT}")
mkdir -p "${2:?usage: body-spin.sh BUILD OUT}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/body-spin.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <limits>

#include "chrono/collision/ChCollisionShapeSphere.h"
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChContactMaterialNSC.h"
#include "chrono/physics/ChSystemNSC.h"

using namespace chrono;

int main() {
    ChSystemNSC sys;
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    sys.SetGravitationalAcceleration(VNULL);
    sys.SetMaxPenetrationRecoverySpeed(8.);
    sys.SetSolverType(ChSolver::Type::BARZILAIBORWEIN);
    auto solver = sys.GetSolver()->AsIterative();
    solver->EnableDiagonalPreconditioner(false);
    solver->SetMaxIterations(300);
    solver->SetTolerance(1e-11);
    auto material = std::make_shared<ChContactMaterialNSC>();
    material->SetFriction(0.125f);
    material->SetRestitution(0);

    auto sphere = [&](bool fixed) {
        auto body = std::make_shared<ChBody>();
        body->SetFixed(fixed);
        body->SetMass(1.);
        body->SetInertiaXX({1, 1, 1});
        body->AddCollisionShape(std::make_shared<ChCollisionShapeSphere>(material, 0.5));
        body->GetCollisionModel()->SetEnvelope(0);
        body->GetCollisionModel()->SetSafeMargin(0);
        body->EnableCollision(true);
        sys.AddBody(body);
        return body;
    };
    auto body = sphere(false);
    sphere(true);
    constexpr double dt = 1. / 256;
    body->SetPos({0, 0, 1 + 15.5 * dt});
    body->SetPosDt({0, 0, -1});
    body->SetRot({0, 1 + std::numeric_limits<double>::epsilon(), 0, 0});
    body->SetRotDt({0, 0, 1, 0});
    body->SetAngVelParent({-0.5, 0.75, 0.125});

    std::cout << std::setprecision(17);
    auto vector = [](const ChVector3d& v) { std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z(); };
    for (int i = 0; i <= 17; ++i) {
        if (i && !sys.DoStepDynamics(dt))
            return 1;
        std::cout << i;
        vector(body->GetPos());
        const auto& q = body->GetRot();
        std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
        vector(body->GetPosDt());
        vector(body->GetAngVelParent());
        ChContactable& contact = *body;
        auto slip = contact.GetContactPointSpeed(body->GetPos() - ChVector3d(0, 0, 0.5));
        std::cout << ',' << slip.x() << ',' << slip.y() << ',' << sys.GetNumContacts() << '\n';
    }
    return sys.GetNumContacts() == 1 ? 0 : 1;
}
CPP
# Use the same Eigen alignment as the linked core, e.g. CXXFLAGS=-march=native.
read -r -a flags <<< "${CXXFLAGS:-}"
"$compiler" -std=c++17 -O0 -DNDEBUG -ffp-contract=off "${flags[@]}" \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/body-spin.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/body-spin"
"$out/body-spin" > "$out/body-spin.csv"
