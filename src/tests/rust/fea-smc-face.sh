#!/usr/bin/env bash
# Usage: bash fea-smc-face.sh BUILD OUT (FEA-enabled shared Chrono_core)
# OUT/cpp.csv has 32 headerless rows of 61 fields. Step (1-based), end time,
# seven end position xyz and velocity xyz pairs, contact count, world force
# on upper face 012, signed gap, lower-to-upper normal, lower witness,
# upper witness (all contact data zero on a miss). The last three fields
# give the physical force on point 6, opposite to GetReactionOnNode().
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
#include "chrono/fea/ChLinkNodeFace.h"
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

int main() {
    ChSystemSMC sys;
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    sys.SetNumThreads(1, 1, 1);
    sys.SetGravitationalAcceleration(VNULL);
    sys.SetTimestepper(std::make_shared<ChTimestepperEulerImplicitLinearized>(&sys));
    sys.SetSolver(std::make_shared<ChSolverSparseQR>());
    sys.UseMaterialProperties(false);
    sys.SetContactStiff(false);
    sys.SetContactForceModel(ChSystemSMC::Hooke);
    sys.SetTangentialDisplacementModel(ChSystemSMC::OneStep);
    ChCollisionModel::SetDefaultSuggestedEnvelope(0.);
    auto material = std::make_shared<ChContactMaterialSMC>();
    material->SetKn(1024);
    material->SetKt(512);
    material->SetGn(0);
    material->SetGt(0);
    material->SetAdhesion(0);
    material->SetFriction(.5f);
    auto mesh = std::make_shared<ChMesh>();
    const ChVector3d initial[] = {{0., 0., 7./64.}, {.25, 0., .25}, {0., .25, .25},
                                  {-1., -1., 0.}, {2., -1., 0.}, {-1., 2., 0.}};
    std::array<std::shared_ptr<ChNodeFEAxyz>, 7> nodes;
    for (int i = 0; i < 6; ++i) {
        nodes[i] = std::make_shared<ChNodeFEAxyz>(initial[i]);
        nodes[i]->SetMass(2.);
        if (i < 3)
            nodes[i]->SetPosDt({.5, 0., -.125});
        mesh->AddNode(nodes[i]);
    }
    constexpr double offset = 1. / 16.;
    const auto unit = Vcross(initial[1] - initial[0], initial[2] - initial[0]).GetNormalized();
    const auto origin = .5 * initial[0] + .25 * (initial[1] + initial[2]);
    nodes[6] = std::make_shared<ChNodeFEAxyz>(origin + offset * unit);
    nodes[6]->SetPosDt(nodes[0]->GetPosDt());
    nodes[6]->SetMass(1.);
    mesh->AddNode(nodes[6]);
    auto attach = [&](int i) {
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
    auto link = std::make_shared<ChLinkNodeFace>();
    link->Initialize(nodes[6], nodes[0], nodes[1], nodes[2]);
    link->SetAreaCoords(.25, .25);
    link->SetOffset(offset);
    sys.AddLink(link);

    std::cout << std::setprecision(17);
    for (int step = 1; step <= 32; ++step) {
        std::array<ChVector3d, 7> velocity;
        for (int i = 0; i < 7; ++i)
            velocity[i] = nodes[i]->GetPosDt();
        const auto a = nodes[1]->GetPos() - nodes[0]->GetPos();
        const auto b = nodes[2]->GetPos() - nodes[0]->GetPos();
        const auto cross = Vcross(a, b);
        const auto normal = cross.GetNormalized();
        const auto gap = nodes[6]->GetPos() - nodes[0]->GetPos() - .25 * (a + b) - offset * normal;
        if (!sys.DoStepDynamics(dt))
            throw std::runtime_error("Implicit step failed");
        auto report = std::make_shared<Report>();
        report->upper = upper.get();
        report->lower = lower.get();
        sys.GetContactContainer()->ReportAllContacts(report);
        if ((step == 1 && (report->force - ChVector3d(-2., 0., 16.)).Length() > 1e-12) ||
            (step == 32 && report->count != 0))
            throw std::runtime_error("Expected initial sliding followed by separation");
        const auto reaction = -link->GetReactionOnNode();
        const auto dv = nodes[6]->GetPosDt() - velocity[6];
        const auto va = nodes[1]->GetPosDt() - nodes[0]->GetPosDt();
        const auto vb = nodes[2]->GetPosDt() - nodes[0]->GetPosDt();
        const auto dc = Vcross(va, b) + Vcross(a, vb);
        const auto dn = (dc - normal * Vdot(normal, dc)) / cross.Length();
        const auto projected = nodes[0]->GetPosDt() + .25 * (va + vb) + offset * dn;
        if (!((dv - dt * reaction).Length() < 1e-12 &&
              (gap + dt * (nodes[6]->GetPosDt() - projected)).Length() < 1e-12))
            throw std::runtime_error("Linearized face closure or point impulse mismatch");
        for (int k : {0, 3}) {
            ChVector3d impulse = VNULL;
            for (int i = k; i < k + 3; ++i)
                impulse += 2. * (nodes[i]->GetPosDt() - velocity[i]);
            if (k == 0)
                impulse += dt * reaction;
            if (!((impulse - (k == 0 ? dt : -dt) * report->force).Length() < 1e-12))
                throw std::runtime_error("Triangle momentum mismatch");
        }
        auto vector = [](const ChVector3d& p) {
            std::cout << ',' << p.x() << ',' << p.y() << ',' << p.z();
        };
        std::cout << step << ',' << sys.GetChTime();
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
        vector(reaction);
        std::cout << '\n';
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/bullet.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/bullet"
"$out/bullet" > "$out/cpp.csv"
