#!/usr/bin/env bash
# bash mesh-vertex-spin.sh BUILD OUT [--resistance] (Chrono_core shared build, default float Bullet)
# With --resistance, use NSC only and include rolling and spinning couples.
# Run the same spinning tip against a three-face socket and a flat fan.
# Rows: NSC flag, reverse order, step, time, contact count, then for each of
# tip and plate: position, quaternion (wxyz), velocity, world angular velocity,
# contact force and TOTAL torque at updated COM. Chrono GetContactTorque()
# includes only lever-arm moments, so add the signed direct couples from
# ReportAllContacts on each body. Each hit adds signed distance,
# plate-to-tip normal, plate witness, tip witness, effective radius,
# force and direct couple on the tip (all vectors in world coordinates).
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
tmp=$(mktemp -d "${TMPDIR:-/tmp}/mesh-vertex-spin.XXXXXXXX")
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
#include <string>

using namespace chrono;

void xyz(const ChVector3d& v) {
    std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
}

struct Report : ChContactContainer::ReportContactCallback {
    ChBody* plate;
    bool summing = false;
    ChVector3d tip_couple = VNULL;
    bool OnReportContact(const ChVector3d& a, const ChVector3d& b, const ChMatrix33<>& plane,
                         double gap, double radius, const ChVector3d& force, const ChVector3d& torque,
                         ChContactable* first, ChContactable*, int) override {
        const bool forward = first == plate;
        if (summing) {
            tip_couple += (plane * torque) * (forward ? 1. : -1.);
            return true;
        }
        std::cout << ',' << gap;
        xyz(forward ? plane.GetAxisX() : -plane.GetAxisX());
        xyz(forward ? a : b);
        xyz(forward ? b : a);
        std::cout << ',' << radius;
        xyz((plane * force) * (forward ? 1. : -1.));
        xyz((plane * torque) * (forward ? 1. : -1.));
        return true;
    }
};

void run(bool nsc, bool reverse, bool flat, bool resistance) {
    constexpr double sweep = 1. / 32;
    constexpr double dt = 1. / 1024;
    std::unique_ptr<ChSystem> system;
    std::shared_ptr<ChContactMaterial> material;
    if (nsc) {
        system = std::make_unique<ChSystemNSC>();
        system->SetMaxPenetrationRecoverySpeed(0.01);
        system->SetSolverType(ChSolver::Type::BARZILAIBORWEIN);
        auto solver = system->GetSolver()->AsIterative();
        solver->EnableDiagonalPreconditioner(false);
        solver->SetMaxIterations(300);
        solver->SetTolerance(1e-11);
        material = std::make_shared<ChContactMaterialNSC>();
        material->SetFriction(0.0625f);
        material->SetRestitution(0);
        if (resistance) {
            material->SetRollingFriction(1.f / 32);
            material->SetSpinningFriction(1.f / 64);
        }
    } else {
        system = std::make_unique<ChSystemSMC>();
        material = std::make_shared<ChContactMaterialSMC>();
    }
    system->SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    system->SetGravitationalAcceleration(VNULL);

    auto make_body = [&](bool lower) {
        auto body = std::make_shared<ChBody>();
        body->SetMass(lower ? 5 : 3);
        body->SetInertiaXX({1, 1, 1});
        auto mesh = std::make_shared<ChTriangleMeshConnected>();
        if (lower) {
            const double h = flat ? 0 : 0.5;
            mesh->GetCoordsVertices() = {{0,0,0}, {-2,-2,h}, {2,-2,h}, {0,2,h}};
            mesh->GetIndicesVertices() = {{0,1,2}, {0,2,3}, {0,3,1}};
            body->SetAngVelParent({-0.125,0.25,-0.5});
            body->SetPosDt({-0.25, 0.125, 0});
        } else {
            mesh->GetCoordsVertices() = {{0.0625, 0, 0}, {-0.2, 0.2, 0.25},
                                         {0.2, 0.2, 0.25}, {0, 0.375, 0.375}};
            mesh->GetIndicesVertices() = {{0,1,2}, {1,3,2}};
            body->SetAngVelParent({0.5,1.,2.});
            body->SetPos({-0.0625, 0, 2 * sweep - 1. / 1024});
            body->SetPosDt({1.25, -0.25, -0.125});
        }
        body->AddCollisionShape(std::make_shared<ChCollisionShapeTriangleMesh>(material, mesh, false, false, sweep));
        body->GetCollisionModel()->SetEnvelope(0);
        body->EnableCollision(true);
        return body;
    };
    auto plate = make_body(true);
    auto tip = make_body(false);
    system->AddBody(reverse ? tip : plate);
    system->AddBody(reverse ? plate : tip);
    auto report = std::make_shared<Report>();
    report->plate = plate.get();
    auto lower = plate->AddAccumulator();
    auto upper = tip->AddAccumulator();
    for (int step = 1; step <= 32; ++step) {
        // Equal and opposite normal loads press the meshes together through
        // the initial impact, then pull them apart without a velocity reset.
        double load = step <= 12 ? 64 : -512;
        plate->EmptyAccumulator(lower);
        tip->EmptyAccumulator(upper);
        plate->AccumulateForce(lower, {0, 0, load}, plate->GetPos(), false);
        tip->AccumulateForce(upper, {0, 0, -load}, tip->GetPos(), false);
        if (!system->DoStepDynamics(dt))
            throw std::runtime_error("Dynamics step failed");
        std::cout << nsc << ',' << reverse << ',' << step << ',' << system->GetChTime()
                  << ',' << system->GetNumContacts();
        // Read the independent contact couples before writing the body totals.
        if (resistance) {
            report->summing = true;
            report->tip_couple = VNULL;
            system->GetContactContainer()->ReportAllContacts(report);
            report->summing = false;
        }
        for (const auto& body : {tip, plate}) {
            xyz(body->GetPos());
            auto q = body->GetRot();
            std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
            xyz(body->GetPosDt());
            xyz(body->GetAngVelParent());
            xyz(body->GetContactForce());
            auto torque = body->GetContactTorque();
            if (resistance)
                torque += (body == tip ? 1. : -1.) * report->tip_couple;
            xyz(torque);
        }
        system->GetContactContainer()->ReportAllContacts(report);
        std::cout << '\n';
    }
}

int main(int argc, char** argv) {
    if (argc != 3) return 2;
    std::cout << std::setprecision(17);
    const bool resistance = std::string(argv[1]) == "resistance";
    const bool flat = std::string(argv[2]) == "flat";
    for (bool nsc : {false, true}) {
        if (resistance && !nsc) continue;
        for (bool reverse : {false, true})
            run(nsc, reverse, flat, resistance);
    }
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$build" -isystem "$eigen" \
    "$tmp/reference.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
case ${3:-} in
    --resistance)
        "$tmp/reference" resistance socket > "$out/mesh-vertex-resistance.csv"
        "$tmp/reference" resistance flat > "$out/mesh-vertex-flat-resistance.csv"
        ;;
    "")
        "$tmp/reference" standard socket > "$out/mesh-vertex-spin.csv"
        "$tmp/reference" standard flat > "$out/mesh-vertex-flat.csv"
        ;;
    *) echo "Expected --resistance" >&2; exit 1 ;;
esac
