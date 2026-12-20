#!/usr/bin/env bash
# Generate the moving rigid mesh/BST trajectory with an FEA-enabled Chrono_core.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/rigid.cpp" <<'CPP'
#include <array>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <memory>
#include <stdexcept>

#include "chrono/collision/ChCollisionShapeTriangleMesh.h"
#include "chrono/geometry/ChTriangleMeshConnected.h"
#include "chrono/fea/ChContactSurfaceMesh.h"
#include "chrono/fea/ChElementShellBST.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/solver/ChSolverLumped.h"
#include "chrono/timestepper/ChTimestepperExplicit.h"

using namespace chrono;
using namespace chrono::fea;

// Normalize the SMC report to the world force and witness on the rigid mesh.
struct ContactReport : ChContactContainer::ReportContactCallback {
    ChBody* rigid;
    ChVector3d point;
    ChVector3d force;

    bool OnReportContact(const ChVector3d& a, const ChVector3d& b, const ChMatrix33<>& plane,
                         double, double, const ChVector3d& local, const ChVector3d&,
                         ChContactable* first, ChContactable* second, int) override {
        if (first != rigid && second != rigid)
            throw std::runtime_error("Unexpected contact pair");
        point = first == rigid ? a : b;
        const ChVector3d world = plane * local;
        force = first == rigid ? -world : world;
        return true;
    }
};

int main(int argc, char** argv) {
    if (argc != 2)
        return 1;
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
    const ChVector3d positions[] = {{-1, -1, 0}, {1, -1, 0}, {0, 1, 0}};
    std::array<std::shared_ptr<ChNodeFEAxyz>, 3> nodes;
    for (size_t i = 0; i < nodes.size(); ++i) {
        nodes[i] = std::make_shared<ChNodeFEAxyz>(positions[i]);
        nodes[i]->SetMass(0.);
        mesh->AddNode(nodes[i]);
    }
    auto face = std::make_shared<ChElementShellBST>();
    face->SetNodes(nodes[0], nodes[1], nodes[2], nullptr, nullptr, nullptr);
    face->AddLayer(0.1, 0., material);
    mesh->AddElement(face);
    auto skin = std::make_shared<ChContactSurfaceMesh>(contact);
    skin->AddFacesFromBoundary(*mesh, sweep, true);
    mesh->AddContactSurface(skin);
    sys.Add(mesh);

    // Off-centre tip at (-0.375, -0.25, sweep) starts above the plate.
    auto triangle = std::make_shared<ChTriangleMeshConnected>();
    triangle->AddTriangle({0.125, 0.125, -0.25}, {-0.125, 0.125, 0.25}, {0.125, -0.125, 0.25});
    auto rigid = std::make_shared<ChBody>();
    rigid->SetMass(1.);
    rigid->SetInertiaXX(ChVector3d(inertia, inertia, inertia));
    rigid->SetPos(ChVector3d(-0.5, -0.375, 0.25 + sweep));
    rigid->SetPosDt(velocity);
    rigid->AddCollisionShape(std::make_shared<ChCollisionShapeTriangleMesh>(
        contact, triangle, false, false, sweep));
    rigid->EnableCollision(true);
    sys.AddBody(rigid);

    auto report = std::make_shared<ContactReport>();
    report->rigid = rigid.get();
    auto write = [&](const ChVector3d& v) {
        if (!std::isfinite(v.Length()))
            throw std::runtime_error("Non-finite state");
        csv << ',' << v.x() << ',' << v.y() << ',' << v.z();
    };
    for (int step = 0; step < 256; ++step) {
        const auto center = rigid->GetPos();
        const auto speed = rigid->GetPosDt();
        const auto omega = rigid->GetAngVelParent();
        if (!sys.DoStepDynamics(dt))
            throw std::runtime_error("Step failed");
        if (sys.GetNumContacts() > 1)
            throw std::runtime_error("Expected at most one tip contact");

        report->point = center;
        report->force = VNULL;
        sys.GetContactContainer()->ReportAllContacts(report);
        const auto torque = Vcross(report->point - center, report->force);
        if (step == 0 && (report->force - ChVector3d(-1.125, 0., 4.125)).Length() > 1e-10)
            throw std::runtime_error("Unexpected initial force");
        // The rigid mesh has unit mass and isotropic inertia. Each shell
        // node has one third of the 12 kg reference mass.
        auto momentum = rigid->GetPosDt();
        for (const auto& node : nodes)
            momentum += 4. * node->GetPosDt();
        if ((momentum - velocity).Length() > 1e-10 ||
            (rigid->GetPosDt() - speed - report->force * dt).Length() > 1e-10 ||
            ((rigid->GetAngVelParent() - omega) * inertia - torque * dt).Length() > 1e-10)
            throw std::runtime_error("Unexpected contact impulse");

        csv << step << ',' << sys.GetNumContacts();
        for (const auto& node : nodes) {
            write(node->GetPos());
            write(node->GetPosDt());
        }
        write(rigid->GetPos());
        write(rigid->GetPosDt());
        write(rigid->GetAngVelParent());
        const auto q = rigid->GetRot();
        csv << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
        write(report->force);
        csv << '\n';
    }
    csv.close();
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/rigid.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/rigid"
"$out/rigid" "$out/cpp.csv"
