#!/usr/bin/env bash
# Usage: bash fea-plane.sh BUILD OUT [--rebound|--triangle] (FEA-enabled shared Chrono_core)
# OUT/cpp.csv: mu, step, time, position[3], velocity[3], count, plane force on node[3].
# --rebound sets restitution 0.5 and minimum bounce speed 1/256.
# --triangle uses a finite two-sided surface and constant load (4, 0, -8).
# Contact selection uses the incoming position. Output positions and velocities
# include the projection at the end of the step. No header.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
if (( $# > 3 )) || [[ $# == 3 && $3 != --rebound && $3 != --triangle ]]; then
    echo "Usage: $0 BUILD OUT [--rebound|--triangle]" >&2
    exit 2
fi
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/plane.cpp" <<'CPP'
#include <algorithm>
#include <cmath>
#include <string>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>

#include "chrono/collision/ChCollisionInfo.h"
#include "chrono/fea/ChContactSurfaceNodeCloud.h"
#include "chrono/fea/ChElementBar.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChContactContainer.h"
#include "chrono/physics/ChContactMaterialNSC.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/solver/ChSolverLumpedPSOR.h"
#include "chrono/timestepper/ChTimestepperExplicit.h"

using namespace chrono;
using namespace chrono::fea;

constexpr double radius = 1./8.;
constexpr double edge = 1./32.;
constexpr double dt = 1./128.;

// Use the NSC contact container and its Jacobians but prescribe exact
// witnesses to avoid collision envelope and single-precision rounding.
struct Plane : ChSystem::CustomCollisionCallback {
    std::shared_ptr<ChContactMaterialNSC> material;
    ChContactSurfaceNodeCloud cloud;
    ChContactNodeXYZ node;
    ChCollisionModel surface, tip;
    bool triangle = false;

    // Vertices (edge,-1,0), (edge,1,0), (-1,0,0). All motion is
    // confined to y=0, so the closest point lies on the x-axis.
    ChVector3d closest() const {
        const auto& p = node.GetPos();
        if (triangle && p.y() != 0.)
            throw std::runtime_error("Expected planar motion");
        return ChVector3d(triangle ? std::clamp(p.x(), -1., edge) : p.x(), p.y(), 0.);
    }

    double gap() const {
        const auto& p = node.GetPos();
        return (triangle ? (p - closest()).Length() : p.z()) - radius;
    }

    Plane(ChBody* ground, ChMesh* mesh, ChNodeFEAxyz* free, double mu)
        : material(std::make_shared<ChContactMaterialNSC>()), cloud(material, mesh), node(free, &cloud) {
        material->SetFriction(mu);
        material->SetRestitution(0.);
        surface.SetContactable(ground);
        tip.SetContactable(&node);
    }

    void OnCustomCollision(ChSystem* sys) override {
        const auto& p = node.GetPos();
        if (gap() > 0.)
            return;
        ChCollisionInfo info;
        info.modelA = &surface;
        info.modelB = &tip;
        info.distance = gap();
        info.vpA = closest();
        info.vN = triangle ? (p - info.vpA).GetNormalized() : VECT_Z;
        info.vpB = p - radius * info.vN;
        sys->GetContactContainer()->AddContact(info, material, material);
    }
};

struct Report : ChContactContainer::ReportContactCallback {
    ChContactNodeXYZ* node;
    ChVector3d force = VNULL;
    int count = 0;
    double fn = 0., ft = 0.;
    bool OnReportContact(const ChVector3d&, const ChVector3d&, const ChMatrix33<>& plane,
                         double, double, const ChVector3d& reaction, const ChVector3d&,
                         ChContactable* first, ChContactable* second, int) override {
        if (++count > 1 || (first != node && second != node))
            throw std::runtime_error("Unexpected node contact");
        fn = reaction.x();
        ft = std::hypot(reaction.y(), reaction.z());
        force = (second == node ? 1. : -1.) * (plane * reaction);
        return true;
    }
};

void run(double mu, bool rebound, bool triangle) {
    ChSystemNSC sys;
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    sys.SetNumThreads(1, 1, 1);
    sys.SetGravitationalAcceleration(VNULL);
    if (rebound)
        sys.SetMinBounceSpeed(1./256.);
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
    auto anchor = std::make_shared<ChNodeFEAxyz>(ChVector3d(0., 0., 1. + radius));
    auto tip = std::make_shared<ChNodeFEAxyz>(ChVector3d(0., 0., radius));
    anchor->SetMass(0.);
    tip->SetMass(0.);
    anchor->SetFixed(true);
    mesh->AddNode(anchor);
    mesh->AddNode(tip);
    auto bar = std::make_shared<ChElementBar>();
    bar->SetNodes(anchor, tip);
    bar->SetArea(.25);
    bar->SetDensity(16.);
    bar->SetYoungModulus(400.);
    bar->SetRayleighDamping(1./64.);
    mesh->AddElement(bar);
    sys.Add(mesh);
    auto ground = std::make_shared<ChBody>();
    ground->SetFixed(true);
    sys.AddBody(ground);
    auto plane = std::make_shared<Plane>(ground.get(), mesh.get(), tip.get(), mu);
    if (rebound)
        plane->material->SetRestitution(.5f);
    plane->triangle = triangle;
    sys.RegisterCustomCollisionCallback(plane);

    bool tangential = false, separated = false, edge_hit = false;
    for (int step = 1; step <= 128; ++step) {
        const auto velocity = tip->GetPosDt();
        const bool active = plane->gap() <= 0.;
        edge_hit |= active && tip->GetPos().x() > edge;
        const ChVector3d load = triangle ? ChVector3d(4., 0., -8.) :
            (step <= 64 ? ChVector3d(3., 4., -4.) : ChVector3d(0., 0., 8.));
        tip->SetForce(load);
        const auto internal = (anchor->GetPos() - tip->GetPos()).GetNormalized() *
                              (step == 1 ? 0. : bar->GetCurrentForce());
        if (!sys.DoStepDynamics(dt))
            throw std::runtime_error("Step failed");
        auto report = std::make_shared<Report>();
        report->node = &plane->node;
        sys.GetContactContainer()->ReportAllContacts(report);
        if (report->count != active || sys.GetNumContacts() != report->count || solver->GetIterations() != 4)
            throw std::runtime_error("Unexpected contact or sweep count");
        const auto& f = report->force;
        // With zero friction the free speed after the first force update is
        // -1/64, so restitution 0.5 gives +1/128 and a normal reaction of 6 N.
        if (rebound && step == 1 && mu == 0. && (tip->GetPosDt().z() != 1./128. || f.z() != 6.))
            throw std::runtime_error("Unexpected first rebound");
        tangential |= report->ft > 1e-8;
        separated |= step > 64 && !active;
        if (!(report->fn >= 0. && report->ft <= mu * report->fn + 1e-12))
            throw std::runtime_error("Invalid contact cone");
        // The moving end receives half of the 4 kg bar mass.
        const auto impulse = dt * (load + internal + f);
        if (!((2. * (tip->GetPosDt() - velocity) - impulse).Length() < 1e-11))
            throw std::runtime_error("Unexpected node impulse");
        std::cout << mu << ',' << step << ',' << sys.GetChTime();
        for (const auto& v : {tip->GetPos(), tip->GetPosDt()})
            std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
        std::cout << ',' << report->count << ',' << f.x() << ',' << f.y() << ',' << f.z() << '\n';
    }
    if (triangle && edge_hit != (mu < 1.))
        throw std::runtime_error("Unexpected edge contact");
    if (separated != (!triangle || mu < 1.) || tangential != (mu > 0.))
        throw std::runtime_error("Expected sliding friction and release");
}

int main(int argc, char** argv) {
    const std::string mode = argc == 2 ? argv[1] : "";
    const bool triangle = mode == "--triangle";
    std::cout << std::setprecision(17);
    for (double mu : {0., .5, 2.})
        run(triangle ? mu / 2. : mu, mode == "--rebound", triangle);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/plane.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/plane"
"$out/plane" "${@:3}" > "$out/cpp.csv"
