#!/usr/bin/env bash
# Usage: bash fea-edge.sh BUILD OUT [--rebound|--radii] (FEA-enabled shared Chrono_core)
# OUT/cpp.csv, no header: mu, step, time, four position/velocity
# pairs in free node order, contact count, world force on segment 0–1.
# --rebound gives only the edge contact restitution .5 at minimum bounce speed 1/256.
# --radii also offsets the edge witnesses using upper radius 1/32 and lower radius 3/32.
set -euo pipefail
if (( $# > 3 )) || [[ $# == 3 && $3 != --rebound && $3 != --radii ]]; then
    echo "Expected BUILD OUT [--rebound|--radii]" >&2
    exit 2
fi
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/edge.cpp" <<'CPP'
#include <array>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>

#include "chrono/collision/ChCollisionInfo.h"
#include "chrono/fea/ChContactSurfaceSegmentSet.h"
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
using Nodes = std::array<std::shared_ptr<ChNodeFEAxyz>, 8>;

// Closest points are interior throughout this crossing. Insert lower as
// A and upper as B, so the reported force acts on the upper segment.
struct Edges : ChSystem::CustomCollisionCallback {
    std::shared_ptr<ChContactMaterialNSC> material;
    ChContactSurfaceSegmentSet skin;
    ChContactSegmentXYZ upper, lower;
    ChCollisionModel bottom, top;
    std::array<double, 4> weights;
    bool active = false;

    const double upper_radius, lower_radius;

    Edges(ChMesh* mesh, const Nodes& nodes, double mu, bool rebound, bool unequal)
        : material(std::make_shared<ChContactMaterialNSC>()), skin(material, mesh),
          upper(nodes[0], nodes[1], &skin), lower(nodes[2], nodes[3], &skin),
          upper_radius(unequal ? 1./32. : 1./16.), lower_radius(unequal ? 3./32. : 1./16.) {
        material->SetFriction(mu);
        material->SetRestitution(rebound ? .5f : 0.f);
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
        weights = {1. - u, u, -(1. - v), -v};
        const double distance = (p - q).Length();
        const double radius = upper_radius + lower_radius;
        active = distance <= radius;
        if (!active)
            return;
        ChCollisionInfo info;
        info.modelA = &bottom;
        info.modelB = &top;
        info.distance = distance - radius;
        info.vN = (p - q).GetNormalized();
        info.vpA = q + lower_radius * info.vN;
        info.vpB = p - upper_radius * info.vN;
        sys->GetContactContainer()->AddContact(info, material, material);
    }
};

struct Report : ChContactContainer::ReportContactCallback {
    ChContactSegmentXYZ* upper;
    ChVector3d force = VNULL;
    int count = 0;
    double fn = 0., ft = 0.;
    bool OnReportContact(const ChVector3d&, const ChVector3d&, const ChMatrix33<>& plane,
                         double, double, const ChVector3d& reaction, const ChVector3d&,
                         ChContactable* first, ChContactable* second, int) override {
        if (++count > 1 || second != upper)
            throw std::runtime_error("Unexpected segment contact");
        fn = reaction.x();
        ft = std::hypot(reaction.y(), reaction.z());
        force = plane * reaction;
        return true;
    }
};

void run(double mu, bool rebound, bool unequal) {
    ChSystemNSC sys;
    if (rebound)
        sys.SetMinBounceSpeed(1./256.);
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
    const ChVector3d initial[4] = {{-.375, 0., .125}, {.625, 0., .125},
                                  {0., -.625, 0.}, {0., .375, 0.}};
    Nodes nodes;
    for (int i = 0; i < 8; ++i) {
        auto position = initial[i % 4];
        if (i >= 4)
            position.z() += i < 6 ? 1. : -1.;
        nodes[i] = std::make_shared<ChNodeFEAxyz>(position);
        nodes[i]->SetMass(0.);
        nodes[i]->SetFixed(i >= 4);
        mesh->AddNode(nodes[i]);
    }
    std::array<std::shared_ptr<ChElementBar>, 4> bars;
    for (int i = 0; i < 4; ++i) {
        auto bar = std::make_shared<ChElementBar>();
        bar->SetNodes(nodes[i], nodes[i+4]);
        bar->SetArea(.25);
        bar->SetDensity(16.);
        bar->SetYoungModulus(400.);
        bar->SetRayleighDamping(1./64.);
        mesh->AddElement(bar);
        bars[i] = bar;
    }
    sys.Add(mesh);
    auto contact = std::make_shared<Edges>(mesh.get(), nodes, mu, rebound, unequal);
    sys.RegisterCustomCollisionCallback(contact);

    bool tangential = false, separated = false;
    for (int step = 1; step <= 64; ++step) {
        nodes[0]->SetForce(step <= 32 ? ChVector3d(1., 0., -8.) : ChVector3d(0., 0., 8.));
        std::array<ChVector3d, 4> velocity, applied;
        for (int i = 0; i < 4; ++i) {
            velocity[i] = nodes[i]->GetPosDt();
            const auto axis = (nodes[i+4]->GetPos() - nodes[i]->GetPos()).GetNormalized();
            applied[i] = nodes[i]->GetForce() + axis * (step == 1 ? 0. : bars[i]->GetCurrentForce());
        }
        if (!sys.DoStepDynamics(dt))
            throw std::runtime_error("Step failed");
        auto report = std::make_shared<Report>();
        report->upper = &contact->upper;
        sys.GetContactContainer()->ReportAllContacts(report);
        if (report->count != contact->active || sys.GetNumContacts() != report->count || solver->GetIterations() != 4)
            throw std::runtime_error("Unexpected contact or sweep count");
        const auto& f = report->force;
        tangential |= report->ft > 1e-8;
        separated |= step > 32 && !contact->active;
        if (!(report->fn >= 0. && report->ft <= mu * report->fn + 1e-12))
            throw std::runtime_error("Invalid contact cone");
        std::cout << mu << ',' << step << ',' << sys.GetChTime();
        for (int i = 0; i < 4; ++i) {
            // Each free node has mass 2. The lower segment receives the opposite
            // contact force distributed by the incoming segment weights.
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

int main(int argc, char** argv) {
    const std::string mode = argc == 2 ? argv[1] : "";
    std::cout << std::setprecision(17);
    for (double mu : {0., .5})
        run(mu, mode == "--rebound" || mode == "--radii", mode == "--radii");
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/edge.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/edge"
"$out/edge" "${@:3}" > "$out/cpp.csv"
