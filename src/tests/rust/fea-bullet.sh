#!/usr/bin/env bash
# Usage: bash fea-bullet.sh BUILD OUT (FEA-enabled shared Chrono_core)
# OUT/cpp.csv, no header: mu, step, time, six position/velocity pairs
# in free node order, contact count, world force on upper triangle 012,
# signed gap, lower-to-upper normal, lower witness, upper witness (zeros on miss).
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
#include "chrono/fea/ChElementBar.h"
#include "chrono/fea/ChElementShellBST.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/utils/ChUtilsGeometry.h"
#include "chrono/physics/ChContactContainer.h"
#include "chrono/physics/ChContactMaterialNSC.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/solver/ChSolverLumpedPSOR.h"
#include "chrono/timestepper/ChTimestepperExplicit.h"

using namespace chrono;
using namespace chrono::fea;

constexpr double dt = 1./128.;
using Nodes = std::array<std::shared_ptr<ChNodeFEAxyz>, 12>;

struct Report : ChContactContainer::ReportContactCallback {
    ChContactTriangleXYZ *upper, *lower;
    ChVector3d force = VNULL, normal = VNULL, low = VNULL, high = VNULL;
    double gap = 0.;
    int count = 0;
    double fn = 0., ft = 0.;
    bool OnReportContact(const ChVector3d& a, const ChVector3d& b, const ChMatrix33<>& plane,
                         double distance, double, const ChVector3d& reaction, const ChVector3d&,
                         ChContactable* first, ChContactable* second, int) override {
        if (++count > 1 || first != upper || second != lower)
            throw std::runtime_error("Unexpected triangle contact");
        fn = reaction.x();
        ft = std::hypot(reaction.y(), reaction.z());
        gap = distance;
        // Bullet supplies the force on B (lower). Record the opposite
        // force and normal so the load on the upper triangle is explicit.
        low = b;
        high = a;
        normal = -plane.GetAxisX();
        force = -(plane * reaction);
        if (!(gap < 0. && normal.z() > 0. && (high - low - gap * normal).Length() < 1e-8))
            throw std::runtime_error("Unexpected contact witnesses");
        return true;
    }
};

void run(double mu) {
    ChSystemNSC sys;
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    sys.SetNumThreads(1, 1, 1);
    sys.SetGravitationalAcceleration(VNULL);
    auto integrator = std::make_shared<ChTimestepperEulerSemiImplicit>(&sys);
    auto projected = std::make_shared<ChTimestepperExplicitProjected>(&sys, integrator);
    projected->SetStabilizationFactor(.75);
    projected->SetMaxPenetrationRecoverySpeed(1./256.);
    sys.SetTimestepper(projected);
    auto solver = std::make_shared<ChSolverLumpedPSOR>();
    solver->SetMaxIterations(4);
    solver->SetTolerance(0.);
    solver->EnableWarmStart(false);
    sys.SetSolver(solver);

    auto mesh = std::make_shared<ChMesh>();
    mesh->SetAutomaticGravity(false);
    const ChVector3d initial[6] = {{-.375, 0., .125}, {.625, 0., .125}, {0., -.5, .625},
                                  {0., -.625, 0.}, {0., .375, 0.}, {-.5, 0., -.5}};
    Nodes nodes;
    for (int i = 0; i < 12; ++i) {
        auto position = initial[i % 6];
        if (i >= 6)
            position.z() += i < 9 ? 1. : -1.;
        nodes[i] = std::make_shared<ChNodeFEAxyz>(position);
        nodes[i]->SetMass(0.);
        nodes[i]->SetFixed(i >= 6);
        mesh->AddNode(nodes[i]);
    }
    std::array<std::shared_ptr<ChElementBar>, 6> bars;
    for (int i = 0; i < 6; ++i) {
        auto bar = std::make_shared<ChElementBar>();
        bar->SetNodes(nodes[i], nodes[i+6]);
        bar->SetArea(.25);
        bar->SetDensity(16.);
        bar->SetYoungModulus(400.);
        bar->SetRayleighDamping(1./64.);
        mesh->AddElement(bar);
        bars[i] = bar;
    }
    ChCollisionModel::SetDefaultSuggestedEnvelope(0.);
    auto attach = [&](int i) {
        auto material = std::make_shared<ChContactMaterialNSC>();
        material->SetFriction(mu);
        material->SetRestitution(0.);
        auto skin = std::make_shared<ChContactSurfaceMesh>(material);
        // AddFace is private. Feed its public boundary builder one triangle
        // with the same live nodes. Only the bars contribute mass and stiffness.
        ChMesh boundary;
        auto face = std::make_shared<ChElementShellBST>();
        face->SetNodes(nodes[i], nodes[i+1], nodes[i+2], nullptr, nullptr, nullptr);
        boundary.AddElement(face);
        skin->AddFacesFromBoundary(boundary, 1./16., true);
        mesh->AddContactSurface(skin);
        auto triangle = skin->GetTrianglesXYZ().at(0);
        if (skin->GetNumTriangles() != 1 || triangle->GetCollisionModel()->GetEnvelope() != 0.)
            throw std::runtime_error("Unexpected collision surface");
        for (int j = 0; j < 3; ++j)
            if (triangle->GetNode(j) != nodes[i+j])
                throw std::runtime_error("Unexpected winding");
        return triangle;
    };
    auto upper = attach(0);
    auto lower = attach(3);
    sys.Add(mesh);

    bool tangential = false;
    for (int step = 1; step <= 64; ++step) {
        nodes[0]->SetForce(step <= 32 ? ChVector3d(1., 0., -8.) : ChVector3d(0., 0., 8.));
        std::array<ChVector3d, 6> position, velocity, applied;
        for (int i = 0; i < 6; ++i) {
            position[i] = nodes[i]->GetPos();
            velocity[i] = nodes[i]->GetPosDt();
            const auto axis = (nodes[i+6]->GetPos() - nodes[i]->GetPos()).GetNormalized();
            applied[i] = nodes[i]->GetForce() + axis * (step == 1 ? 0. : bars[i]->GetCurrentForce());
        }
        if (!sys.DoStepDynamics(dt))
            throw std::runtime_error("Step failed");
        auto report = std::make_shared<Report>();
        report->upper = upper.get();
        report->lower = lower.get();
        sys.GetContactContainer()->ReportAllContacts(report);
        if (sys.GetNumContacts() != report->count || solver->GetIterations() != 4)
            throw std::runtime_error("Unexpected contact or sweep count");
        const auto& f = report->force;
        tangential |= report->ft > 1e-8;
        // Initial tangency does not count. At step 33 the unloaded
        // contact persists until the triangles separate on the next step.
        if (report->count != (step >= 2 && step <= 33) || (report->fn > 0.) != (step >= 2 && step <= 32))
            throw std::runtime_error("Unexpected contact or force timing");
        if (!(report->fn >= 0. && report->ft <= mu * report->fn + 1e-12))
            throw std::runtime_error("Invalid contact cone");
        std::array<double, 6> weights{};
        if (report->count) {
            for (int j : {0, 3}) {
                double u, v;
                bool inside;
                ChVector3d projected;
                utils::PointTrianglePlaneDistance(j ? report->low : report->high, position[j], position[j+1],
                                                  position[j+2], u, v, inside, projected);
                const double sign = j ? -1. : 1.;
                weights[j] = sign * (1. - u - v);
                weights[j+1] = sign * u;
                weights[j+2] = sign * v;
            }
        }
        std::cout << mu << ',' << step << ',' << sys.GetChTime();
        for (int i = 0; i < 6; ++i) {
            // Each free node has mass 2. The lower triangle receives the opposite
            // contact force distributed by the incoming barycentric weights.
            const auto impulse = dt * (applied[i] + weights[i] * f);
            if (!((2. * (nodes[i]->GetPosDt() - velocity[i]) - impulse).Length() < 1e-11))
                throw std::runtime_error("Unexpected nodal impulse");
            for (const auto& v : {nodes[i]->GetPos(), nodes[i]->GetPosDt()})
                std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
        }
        std::cout << ',' << report->count << ',' << f.x() << ',' << f.y() << ',' << f.z() << ',' << report->gap;
        for (const auto& v : {report->normal, report->low, report->high})
            std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
        std::cout << '\n';
    }
    if (tangential != (mu > 0.))
        throw std::runtime_error("Unexpected friction");
}

int main() {
    std::cout << std::setprecision(17);
    for (double mu : {0., .5})
        run(mu);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/bullet.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/bullet"
"$out/bullet" > "$out/cpp.csv"
