#!/usr/bin/env bash
# Generate the horizontal cylinder / two-face BST trajectory with an FEA-enabled Chrono_core.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
# Usage: bash shell-cylinder-pair.sh BUILD OUT
# Copy OUT/cpp.csv to rust/tests/shell-cylinder-pair.csv.
# Rows contain step, contact count, four node (position, velocity) pairs,
# cylinder position, velocity, world spin, quaternion wxyz, face mask,
# then (force, cylinder witness) for each of faces 012 and 023.
# State is post-step. Contacts are pre-step and zero-filled when absent.
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/pair.cpp" <<'CPP'
#include <array>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <memory>
#include <stdexcept>

#include "chrono/collision/ChCollisionShapeCylinder.h"
#include "chrono/core/ChRotation.h"
#include "chrono/fea/ChContactSurfaceMesh.h"
#include "chrono/fea/ChElementShellBST.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/solver/ChSolverLumped.h"
#include "chrono/timestepper/ChTimestepperExplicit.h"

using namespace chrono;
using namespace chrono::fea;

// The two slots always identify faces 012 and 023, regardless of callback
// order. A reported witness is on the cylinder, as is the signed world force.
struct ContactReport : ChContactContainer::ReportContactCallback {
    ChBody* body;
    std::array<ChContactable*, 2> faces{};
    std::array<ChVector3d, 2> force, point;
    unsigned int mask = 0;

    bool OnReportContact(const ChVector3d& a, const ChVector3d& b, const ChMatrix33<>& plane,
                         double gap, double, const ChVector3d& local, const ChVector3d&,
                         ChContactable* first, ChContactable* second, int) override {
        for (size_t i = 0; i < faces.size(); ++i) {
            const bool forward = first == faces[i] && second == body;
            const bool reverse = second == faces[i] && first == body;
            if (!forward && !reverse)
                continue;
            if (mask & (1u << i))
                throw std::runtime_error("Duplicate contact on a shell face");
            mask |= 1u << i;
            point[i] = forward ? b : a;
            const ChVector3d world = plane * local;
            force[i] = forward ? world : -world;
            return true;
        }
        throw std::runtime_error("Unexpected contact pair");
    }
};

int main(int argc, char** argv) {
    if (argc != 2)
        return 1;
    constexpr double margin = 1. / 128.;
    constexpr double sweep = 1. / 32.;
    std::ofstream csv(argv[1]);
    csv.exceptions(std::ios::badbit | std::ios::failbit);
    csv << std::setprecision(17);
    constexpr double dt = 1. / 1024.;
    constexpr double inertia = 0.025;
    const ChVector3d velocity(0.25, 0., -0.125);

    ChSystemSMC sys;
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    sys.SetNumThreads(1, 1, 1);
    sys.SetGravitationalAcceleration(VNULL);
    sys.UseMaterialProperties(false);
    sys.SetContactForceModel(ChSystemSMC::Hooke);
    sys.SetTangentialDisplacementModel(ChSystemSMC::OneStep);
    sys.SetContactStiff(false);
    sys.SetTimestepper(std::make_shared<ChTimestepperEulerSemiImplicit>(&sys));
    sys.SetSolver(std::make_shared<ChSolverLumped>());

    auto contact = std::make_shared<ChContactMaterialSMC>();
    contact->SetKn(128);
    contact->SetKt(4096);
    contact->SetGn(2);
    contact->SetGt(1);
    contact->SetFriction(0.5f);
    contact->SetRestitution(0.4f);

    auto mesh = std::make_shared<ChMesh>();
    mesh->SetAutomaticGravity(false);
    auto elastic = std::make_shared<ChElasticityKirchhoffIsothropic>(1000., 0.);
    auto material = std::make_shared<ChMaterialShellKirchhoff>(elastic);
    material->SetDensity(60.);
    const ChVector3d positions[] = {{-1, -1, 0}, {1, -1, 0}, {1, 1, 0}, {-1, 1, 0}};
    std::array<std::shared_ptr<ChNodeFEAxyz>, 4> nodes;
    for (size_t i = 0; i < nodes.size(); ++i) {
        nodes[i] = std::make_shared<ChNodeFEAxyz>(positions[i]);
        nodes[i]->SetMass(0.);
        mesh->AddNode(nodes[i]);
    }
    // BST neighbor slots 3,4,5 are opposite local nodes 0,1,2.
    // Supply the node across the diagonal so the shared edge resists bending.
    auto lower = std::make_shared<ChElementShellBST>();
    auto upper = std::make_shared<ChElementShellBST>();
    lower->SetNodes(nodes[0], nodes[1], nodes[2], nullptr, nodes[3], nullptr);
    upper->SetNodes(nodes[0], nodes[2], nodes[3], nullptr, nullptr, nodes[1]);
    for (const auto& face : {lower, upper}) {
        face->AddLayer(0.1, 0., material);
        mesh->AddElement(face);
    }
    auto skin = std::make_shared<ChContactSurfaceMesh>(contact);
    skin->AddFacesFromBoundary(*mesh, sweep, true);
    mesh->AddContactSurface(skin);
    sys.Add(mesh);

    auto report = std::make_shared<ContactReport>();
    for (const auto& face : skin->GetTrianglesXYZ()) {
        for (int i = 0; i < 3; ++i) {
            if (face->GetNode(i) == nodes[1])
                report->faces[0] = face.get();
            if (face->GetNode(i) == nodes[3])
                report->faces[1] = face.get();
        }
    }
    if (!report->faces[0] || !report->faces[1] || report->faces[0] == report->faces[1])
        throw std::runtime_error("Expected two distinct BST contact triangles");

    auto body = std::make_shared<ChBody>();
    body->SetMass(1.);
    body->SetInertiaXX(ChVector3d(inertia, inertia, inertia));
    body->SetPos({0., 0., 0.125});
    body->SetRot(QuatFromAngleY(CH_PI_2));
    body->SetPosDt(velocity);
    body->AddCollisionShape(std::make_shared<ChCollisionShapeCylinder>(contact, 0.125, 0.25));
    body->GetCollisionModel()->SetSafeMargin(margin);
    body->EnableCollision(true);
    sys.AddBody(body);
    report->body = body.get();

    auto write = [&](const ChVector3d& v) {
        if (!std::isfinite(v.Length()))
            throw std::runtime_error("Non-finite state");
        csv << ',' << v.x() << ',' << v.y() << ',' << v.z();
    };
    bool bent = false;
    for (int step = 0; step < 256; ++step) {
        report->mask = 0;
        report->force.fill(VNULL);
        report->point.fill(VNULL);
        const auto center = body->GetPos();
        const auto speed = body->GetPosDt();
        const auto omega = body->GetAngVelParent();
        if (!sys.DoStepDynamics(dt))
            throw std::runtime_error("Step failed");
        sys.GetContactContainer()->ReportAllContacts(report);
        if (step == 0 && report->mask != 3)
            throw std::runtime_error("Both faces must load the barrel");

        ChVector3d torque = VNULL;
        for (size_t i = 0; i < 2; ++i)
            torque += Vcross(report->point[i] - center, report->force[i]);
        const auto force = report->force[0] + report->force[1];
        if ((body->GetPosDt() - speed - dt * force).Length() > 1e-10 ||
            (inertia * (body->GetAngVelParent() - omega) - dt * torque).Length() > 1e-10)
            throw std::runtime_error("Unexpected cylinder impulse");
        // Each triangle contributes 4 kg to each of its three nodes.
        auto momentum = body->GetPosDt();
        for (size_t i = 0; i < nodes.size(); ++i)
            momentum += (i % 2 ? 4. : 8.) * nodes[i]->GetPosDt();
        if ((momentum - velocity).Length() > 1e-10)
            throw std::runtime_error("Unexpected total linear momentum");

        const auto origin = nodes[0]->GetPos();
        const auto normal = Vcross(nodes[1]->GetPos() - origin, nodes[2]->GetPos() - origin);
        if (std::abs(Vdot(normal, nodes[3]->GetPos() - origin)) > 1e-4 * normal.Length())
            bent = true;
        csv << step << ',' << sys.GetNumContacts();
        for (const auto& node : nodes) {
            write(node->GetPos());
            write(node->GetPosDt());
        }
        write(body->GetPos());
        write(body->GetPosDt());
        write(body->GetAngVelParent());
        const auto q = body->GetRot();
        csv << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
        csv << ',' << report->mask;
        for (size_t i = 0; i < 2; ++i) {
            write(report->force[i]);
            write(report->point[i]);
        }
        csv << '\n';
    }
    csv.close();
    if (!bent)
        throw std::runtime_error("Expected bending across the diagonal");
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/pair.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/pair"
"$out/pair" "$out/cpp.csv"
