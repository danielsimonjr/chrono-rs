#!/usr/bin/env bash
# Usage: bash fea-node-face.sh BUILD OUT [--rebound] (FEA-enabled shared Chrono_core)
# --rebound sets restitution 0.5 and minimum bounce speed 1/256.
# OUT/cpp.csv, no header: mu, step, time, four position/velocity
# pairs in free node order, contact count, world force on node 0.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
if (( $# > 3 )) || [[ $# == 3 && $3 != --rebound ]]; then
    echo "Usage: $0 BUILD OUT [--rebound]" >&2
    exit 2
fi
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/node-face.cpp" <<'CPP'
#include <array>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>

#include "chrono/collision/ChCollisionInfo.h"
#include "chrono/fea/ChContactSurfaceNodeCloud.h"
#include "chrono/fea/ChElementBar.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/fea/ChContactSurfaceMesh.h"
#include "chrono/utils/ChUtilsGeometry.h"
#include "chrono/physics/ChContactContainer.h"
#include "chrono/physics/ChContactMaterialNSC.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/solver/ChSolverLumpedPSOR.h"
#include "chrono/timestepper/ChTimestepperExplicit.h"

using namespace chrono;
using namespace chrono::fea;

constexpr double radius = 1./8.;
constexpr double dt = 1./128.;
using Nodes = std::array<std::shared_ptr<ChNodeFEAxyz>, 8>;

// The contact proxies use the nodes' own variables. Inject only the
// analytical interior contact, leaving the projection to Chrono.
struct NodeFace : ChSystem::CustomCollisionCallback {
    std::shared_ptr<ChContactMaterialNSC> material;
    ChContactSurfaceNodeCloud cloud;
    ChContactSurfaceMesh skin;
    ChContactNodeXYZ node;
    ChContactTriangleXYZ face;
    ChCollisionModel surface, tip;
    std::array<double, 4> weights;
    bool active = false;

    NodeFace(ChMesh* mesh, const Nodes& nodes, double mu)
        : material(std::make_shared<ChContactMaterialNSC>()), cloud(material, mesh), skin(material, mesh),
          node(nodes[0].get(), &cloud), face(nodes[1], nodes[2], nodes[3], &skin) {
        material->SetFriction(mu);
        material->SetRestitution(0.);
        surface.SetContactable(&face);
        tip.SetContactable(&node);
    }

    void OnCustomCollision(ChSystem* sys) override {
        const auto& p = node.GetPos();
        const auto& a = face.GetNode(0)->GetPos();
        const auto& b = face.GetNode(1)->GetPos();
        const auto& c = face.GetNode(2)->GetPos();
        ChCollisionInfo info;
        bool inside;
        double u, v;
        const double height = utils::PointTrianglePlaneDistance(p, a, b, c, u, v, inside, info.vpA);
        if (!inside || !(height > 0.))
            throw std::runtime_error("Expected a positive-side interior projection");
        weights = {1., -(1. - u - v), -u, -v};
        active = height <= radius;
        if (!active)
            return;
        info.modelA = &surface;
        info.modelB = &tip;
        info.distance = height - radius;
        info.vN = Vcross(b-a, c-a).GetNormalized();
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

void run(double mu, bool rebound) {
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
    const ChVector3d initial[4] = {{0., 0., radius}, {-1., -1., 0.}, {1., -1., 0.}, {0., 1., 0.}};
    Nodes nodes;
    for (int i = 0; i < 8; ++i) {
        auto position = initial[i % 4];
        if (i >= 4)
            position.z() += i == 4 ? 1. : -1.;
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
    auto contact = std::make_shared<NodeFace>(mesh.get(), nodes, mu);
    if (rebound)
        contact->material->SetRestitution(.5f);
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
        report->node = &contact->node;
        sys.GetContactContainer()->ReportAllContacts(report);
        if (report->count != contact->active || sys.GetNumContacts() != report->count || solver->GetIterations() != 4)
            throw std::runtime_error("Unexpected contact or sweep count");
        const auto& f = report->force;
        if (rebound && step == 1) {
            // After the free update the node approaches at 8 dt / 2.
            // Check the outgoing velocity relative to the moving face.
            double relative = 0.;
            for (int i = 0; i < 4; ++i)
                relative += contact->weights[i] * nodes[i]->GetPosDt().z();
            if (std::abs(relative - 2. * dt) > 1e-12)
                throw std::runtime_error("Unexpected first rebound");
        }
        tangential |= report->ft > 1e-8;
        separated |= step > 32 && !contact->active;
        if (!(report->fn >= 0. && report->ft <= mu * report->fn + 1e-12))
            throw std::runtime_error("Invalid contact cone");
        std::cout << mu << ',' << step << ',' << sys.GetChTime();
        for (int i = 0; i < 4; ++i) {
            // Each free node has mass 2. The face receives the opposite
            // contact force distributed by the incoming barycentric weights.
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

int main(int argc, char**) {
    std::cout << std::setprecision(17);
    for (double mu : {0., .5})
        run(mu, argc == 2);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/node-face.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/node-face"
"$out/node-face" "${@:3}" > "$out/cpp.csv"
