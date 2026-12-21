#!/usr/bin/env bash
# Usage: bash fea-smc-laws.sh BUILD OUT (FEA-enabled shared Chrono_core)
# OUT/cpp.csv has 192 headerless rows of 53 fields, 32 per case. Case
# (0 Hertz explicit, 1 Hertz material, 2 Hooke material, 3 PlainCoulomb
# explicit, 4 PlainCoulomb material, 5 Flores explicit), step (1-based), time,
# six end position xyz and velocity xyz pairs, contact count, world force
# on upper face 012, signed gap, lower-to-upper normal, lower witness,
# upper witness (all contact data zero on a miss). Both faces move freely.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/bullet.cpp" <<'CPP'
#include <array>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>

#include "chrono/collision/ChCollisionModel.h"
#include "chrono/fea/ChContactSurfaceMesh.h"
#include "chrono/fea/ChElementShellBST.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/physics/ChContactContainer.h"
#include "chrono/physics/ChContactMaterialSMC.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono/timestepper/ChTimestepperImplicit.h"

using namespace chrono;
using namespace chrono::fea;

constexpr double dt = 1./128.;
struct Report : ChContactContainer::ReportContactCallback {
    ChContactTriangleXYZ *upper, *lower;
    int count = 0;
    ChVector3d force = VNULL, normal = VNULL, low = VNULL, high = VNULL;
    double gap = 0.;
    bool OnReportContact(const ChVector3d& a, const ChVector3d& b, const ChMatrix33<>& plane,
                         double distance, double, const ChVector3d& reaction, const ChVector3d&,
                         ChContactable* first, ChContactable* second, int offset) override {
        if (first != upper || second != lower || ++count != 1)
            throw std::runtime_error("Unexpected triangle contact");
        high = a;
        low = b;
        normal = -plane.GetAxisX();
        gap = distance;
        force = -(plane * reaction);
        if (!(gap < 0. && normal.z() > 0. && (high - low - gap * normal).Length() < 2e-8))
            throw std::runtime_error("Unexpected witnesses");
        return true;
    }
};

void run(int id, ChSystemSMC::ContactForceModel law, bool properties) {
    ChSystemSMC sys;
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    sys.SetNumThreads(1, 1, 1);
    sys.SetGravitationalAcceleration(VNULL);
    sys.SetTimestepper(std::make_shared<ChTimestepperEulerImplicitLinearized>(&sys));
    sys.SetSolver(std::make_shared<ChSolverSparseQR>());
    sys.UseMaterialProperties(properties);
    sys.SetCharacteristicImpactVelocity(1.);
    sys.SetSlipVelocityThreshold(1e-4);
    sys.SetAdhesionForceModel(ChSystemSMC::DMT);
    sys.SetContactStiff(false);
    sys.SetContactForceModel(law);
    sys.SetTangentialDisplacementModel(ChSystemSMC::OneStep);
    ChCollisionModel::SetDefaultSuggestedEnvelope(0.);
    auto mesh = std::make_shared<ChMesh>();
    const ChVector3d initial[] = {{0., 0., 7./64.}, {.25, 0., .25}, {0., .25, .25},
                                  {-1., -1., 0.}, {2., -1., 0.}, {-1., 2., 0.}};
    std::array<std::shared_ptr<ChNodeFEAxyz>, 6> nodes;
    for (int i = 0; i < 6; ++i) {
        nodes[i] = std::make_shared<ChNodeFEAxyz>(initial[i]);
        nodes[i]->SetMass(2.);
        if (i < 3)
            nodes[i]->SetPosDt({.5, 0., -.125});
        mesh->AddNode(nodes[i]);
    }
    auto attach = [&](int i) {
        auto material = std::make_shared<ChContactMaterialSMC>();
        material->SetYoungModulus(i == 0 ? 8192 : 16384);
        material->SetPoissonRatio(i == 0 ? .25f : .375f);
        material->SetRestitution(i == 0 ? .5f : .75f);
        material->SetFriction(i == 0 ? .625f : .375f);
        material->SetAdhesionMultDMT(i == 0 ? .25f : .5f);
        material->SetKn(i == 0 ? 4096 : 8192);
        material->SetKt(i == 0 ? 1024 : 2048);
        material->SetGn(i == 0 ? 8 : 16);
        material->SetGt(i == 0 ? 2 : 4);
        auto skin = std::make_shared<ChContactSurfaceMesh>(material);
        // Only borrow the BST topology. There is no shell stiffness or shell mass.
        ChMesh boundary;
        auto face = std::make_shared<ChElementShellBST>();
        face->SetNodes(nodes[i], nodes[i+1], nodes[i+2], nullptr, nullptr, nullptr);
        boundary.AddElement(face);
        skin->AddFacesFromBoundary(boundary, 1./16., true);
        mesh->AddContactSurface(skin);
        auto triangle = skin->GetTrianglesXYZ().at(0);
        if (triangle->GetCollisionModel()->GetEnvelope() != 0.)
            throw std::runtime_error("Unexpected envelope");
        return triangle;
    };
    const auto upper = attach(0);
    const auto lower = attach(3);
    sys.Add(mesh);

    std::cout << std::setprecision(17);
    for (int step = 1; step <= 32; ++step) {
        std::array<ChVector3d, 6> velocity;
        for (int i = 0; i < 6; ++i)
            velocity[i] = nodes[i]->GetPosDt();
        if (!sys.DoStepDynamics(dt))
            throw std::runtime_error("Implicit step failed");
        auto report = std::make_shared<Report>();
        report->upper = upper.get();
        report->lower = lower.get();
        sys.GetContactContainer()->ReportAllContacts(report);
        if (step == 1 && !(report->force.x() < 0. && report->force.z() > 0.))
            throw std::runtime_error("Unexpected initial sliding force");
        for (int k : {0, 3}) {
            ChVector3d impulse = VNULL;
            for (int i = k; i < k + 3; ++i)
                impulse += 2. * (nodes[i]->GetPosDt() - velocity[i]);
            if (!((impulse - (k == 0 ? dt : -dt) * report->force).Length() < 1e-12))
                throw std::runtime_error("Triangle momentum mismatch");
        }
        auto vector = [](const ChVector3d& p) {
            std::cout << ',' << p.x() << ',' << p.y() << ',' << p.z();
        };
        std::cout << id << ',' << step << ',' << sys.GetChTime();
        for (const auto& node : nodes) {
            vector(node->GetPos());
            vector(node->GetPosDt());
        }
        std::cout << ',' << report->count;
        vector(report->force);
        std::cout << ',' << report->gap;
        vector(report->normal);
        vector(report->low);
        vector(report->high);
        std::cout << '\n';
    }
}
int main() {
    run(0, ChSystemSMC::Hertz, false);
    run(1, ChSystemSMC::Hertz, true);
    run(2, ChSystemSMC::Hooke, true);
    run(3, ChSystemSMC::PlainCoulomb, false);
    run(4, ChSystemSMC::PlainCoulomb, true);
    run(5, ChSystemSMC::Flores, false);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/bullet.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/bullet"
"$out/bullet" > "$out/cpp.csv"
