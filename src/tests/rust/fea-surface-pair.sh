#!/usr/bin/env bash
# Usage: bash fea-surface-pair.sh BUILD OUT (FEA-enabled shared Chrono_core)
# OUT/cpp.csv, no header: mu, step, time, six position/velocity pairs
# in free node order, contact count, world force on upper triangle 012.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/surface-pair.cpp" <<'CPP'
#include <array>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>

#include "chrono/collision/ChCollisionInfo.h"
#include "chrono/fea/ChContactSurfaceMesh.h"
#include "chrono/fea/ChElementBar.h"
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

// Closest points stay inside edges 01 and 34. Insert the lower face as
// A and upper as B, so the reported force acts on the upper face.
struct Faces : ChSystem::CustomCollisionCallback {
    std::shared_ptr<ChContactMaterialNSC> material;
    ChContactSurfaceMesh skin;
    ChContactTriangleXYZ upper, lower;
    ChCollisionModel bottom, top;
    std::array<double, 6> weights;
    bool active = false;

    static constexpr double radius = 1./16.;

    Faces(ChMesh* mesh, const Nodes& nodes, double mu)
        : material(std::make_shared<ChContactMaterialNSC>()), skin(material, mesh),
          upper(nodes[0], nodes[1], nodes[2], &skin), lower(nodes[3], nodes[4], nodes[5], &skin) {
        material->SetFriction(mu);
        material->SetRestitution(0.);
        bottom.SetContactable(&lower);
        top.SetContactable(&upper);
    }

    void OnCustomCollision(ChSystem* sys) override {
        ChVector3d p, q;
        double u, v;
        if (!utils::ClosestLinesPoints(upper.GetNode(0)->GetPos(), upper.GetNode(1)->GetPos(),
                                       lower.GetNode(0)->GetPos(), lower.GetNode(1)->GetPos(), p, q, u, v) ||
            !(0. < u && u < 1. && 0. < v && v < 1.))
            throw std::runtime_error("Expected two interior segment witnesses");
        // Check that the remaining corners stay beyond the supporting
        // planes through p and q. The two interior edge points are then
        // the closest points of the complete triangles.
        const auto normal = (p - q).GetNormalized();
        if (!(Vdot(upper.GetNode(2)->GetPos() - p, normal) > 0. &&
              Vdot(lower.GetNode(2)->GetPos() - q, normal) < 0.))
            throw std::runtime_error("Closest feature changed");
        weights = {1. - u, u, 0., -(1. - v), -v, 0.};
        const double distance = (p - q).Length();
        active = distance <= 2. * radius;
        if (!active)
            return;
        ChCollisionInfo info;
        info.modelA = &bottom;
        info.modelB = &top;
        info.distance = distance - 2. * radius;
        info.vN = normal;
        // The shell radius affects the gap. Centerline witnesses give
        // the triangle Jacobians the linear weights on edges 34 and 01.
        info.vpA = q;
        info.vpB = p;
        sys->GetContactContainer()->AddContact(info, material, material);
    }
};

struct Report : ChContactContainer::ReportContactCallback {
    ChContactTriangleXYZ *upper, *lower;
    ChVector3d force = VNULL;
    int count = 0;
    double fn = 0., ft = 0.;
    bool OnReportContact(const ChVector3d&, const ChVector3d&, const ChMatrix33<>& plane,
                         double, double, const ChVector3d& reaction, const ChVector3d&,
                         ChContactable* first, ChContactable* second, int) override {
        if (++count > 1 || first != lower || second != upper)
            throw std::runtime_error("Unexpected triangle contact");
        fn = reaction.x();
        ft = std::hypot(reaction.y(), reaction.z());
        force = plane * reaction;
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
    sys.Add(mesh);
    auto contact = std::make_shared<Faces>(mesh.get(), nodes, mu);
    sys.RegisterCustomCollisionCallback(contact);

    bool tangential = false, separated = false;
    for (int step = 1; step <= 64; ++step) {
        nodes[0]->SetForce(step <= 32 ? ChVector3d(1., 0., -8.) : ChVector3d(0., 0., 8.));
        std::array<ChVector3d, 6> velocity, applied;
        for (int i = 0; i < 6; ++i) {
            velocity[i] = nodes[i]->GetPosDt();
            const auto axis = (nodes[i+6]->GetPos() - nodes[i]->GetPos()).GetNormalized();
            applied[i] = nodes[i]->GetForce() + axis * (step == 1 ? 0. : bars[i]->GetCurrentForce());
        }
        if (!sys.DoStepDynamics(dt))
            throw std::runtime_error("Step failed");
        auto report = std::make_shared<Report>();
        report->upper = &contact->upper;
        report->lower = &contact->lower;
        sys.GetContactContainer()->ReportAllContacts(report);
        if (report->count != contact->active || sys.GetNumContacts() != report->count || solver->GetIterations() != 4)
            throw std::runtime_error("Unexpected contact or sweep count");
        const auto& f = report->force;
        tangential |= report->ft > 1e-8;
        separated |= step > 32 && !contact->active;
        if (!(report->fn >= 0. && report->ft <= mu * report->fn + 1e-12))
            throw std::runtime_error("Invalid contact cone");
        std::cout << mu << ',' << step << ',' << sys.GetChTime();
        for (int i = 0; i < 6; ++i) {
            // Each free node has mass 2. The lower triangle receives the opposite
            // contact force distributed by the incoming edge weights.
            const auto impulse = dt * (applied[i] + contact->weights[i] * f);
            if (!((2. * (nodes[i]->GetPosDt() - velocity[i]) - impulse).Length() < 1e-11))
                throw std::runtime_error("Unexpected nodal impulse");
            for (const auto& v : {nodes[i]->GetPos(), nodes[i]->GetPosDt()})
                std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
        }
        std::cout << ',' << report->count << ',' << f.x() << ',' << f.y() << ',' << f.z() << '\n';
    }
    if (!separated || tangential != (mu > 0.))
        throw std::runtime_error("Unexpected friction or release");
}

int main() {
    std::cout << std::setprecision(17);
    for (double mu : {0., .5})
        run(mu);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/surface-pair.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/surface-pair"
"$out/surface-pair" > "$out/cpp.csv"
