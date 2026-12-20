#!/usr/bin/env bash
# Usage: bash fea-mixed.sh BUILD OUT [--materials|--rebound|--radii] (FEA-enabled shared Chrono_core)
# OUT/cpp.csv, no header: mu, step, time, seven position/velocity
# pairs in free node order, mask (node-face=1, edge-edge=2), world
# force on node 0 from face 123, world force on edge 04 from edge 56.
# --materials uses edge friction .5 - mu and increases the total edge radius by 1/1024.
# --rebound gives only the edge contact restitution .5 at minimum bounce speed 1/256.
# --radii also offsets the edge witnesses using upper radius 1/32 and lower radius 3/32.
set -euo pipefail
if (( $# > 3 )) || [[ $# == 3 && $3 != --materials && $3 != --rebound && $3 != --radii ]]; then
    echo "Expected BUILD OUT [--materials|--rebound|--radii]" >&2
    exit 2
fi
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/mixed.cpp" <<'CPP'
#include <array>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>

#include "chrono/collision/ChCollisionInfo.h"
#include "chrono/fea/ChContactSurfaceSegmentSet.h"
#include "chrono/fea/ChContactSurfaceNodeCloud.h"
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
using Nodes = std::array<std::shared_ptr<ChNodeFEAxyz>, 14>;

// The contact proxies use the nodes' own variables. Inject only the
// analytical interior contact, leaving the projection to Chrono.
struct NodeFace : ChSystem::CustomCollisionCallback {
    std::shared_ptr<ChContactMaterialNSC> material;
    static constexpr double node_radius = 1./8.;
    ChContactSurfaceNodeCloud cloud;
    ChContactSurfaceMesh skin;
    ChContactNodeXYZ node;
    ChContactTriangleXYZ face;
    ChCollisionModel surface, tip;
    std::array<double, 7> weights;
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
        active = height <= node_radius;
        if (!active)
            return;
        info.modelA = &surface;
        info.modelB = &tip;
        info.distance = height - node_radius;
        info.vN = Vcross(b-a, c-a).GetNormalized();
        info.vpB = p - node_radius * info.vN;
        sys->GetContactContainer()->AddContact(info, material, material);
    }
};

// Closest points are interior throughout this crossing. Insert lower as
// A and upper as B, so the reported force acts on the upper segment.
struct Edges : ChSystem::CustomCollisionCallback {
    std::shared_ptr<ChContactMaterialNSC> material;
    ChContactSurfaceSegmentSet skin;
    ChContactSegmentXYZ upper, lower;
    ChCollisionModel bottom, top;
    std::array<double, 7> weights;
    bool active = false;

    const double upper_radius, lower_radius;

    Edges(ChMesh* mesh, const Nodes& nodes, double mu, double radius, bool rebound, bool unequal)
        : material(std::make_shared<ChContactMaterialNSC>()), skin(material, mesh),
          upper(nodes[0], nodes[4], &skin), lower(nodes[5], nodes[6], &skin),
          upper_radius(unequal ? 1./32. : radius), lower_radius(unequal ? 3./32. : radius) {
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
        weights = {1. - u, 0., 0., 0., u, -(1. - v), -v};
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
    const NodeFace& face;
    const Edges& edges;
    int mask = 0;
    int count = 0;
    int tangential = 0;
    ChVector3d node_force = VNULL, edge_force = VNULL;

    Report(const NodeFace& face, const Edges& edges) : face(face), edges(edges) {}

    bool OnReportContact(const ChVector3d&, const ChVector3d&, const ChMatrix33<>& plane,
                         double, double, const ChVector3d& reaction, const ChVector3d&,
                         ChContactable* first, ChContactable* second, int offset) override {
        const auto ft = std::hypot(reaction.y(), reaction.z());
        const bool on_node = second == &face.node;
        const auto& material = on_node ? face.material : edges.material;
        if (ft > 1e-8)
            tangential |= on_node ? 1 : 2;
        if (!(reaction.x() >= 0. && ft <= material->GetStaticFriction() * reaction.x() + 1e-12))
            throw std::runtime_error("Invalid contact cone");
        // The NSC container inserts sliding triplets in callback order.
        if (offset != 3 * count++)
            throw std::runtime_error("Unexpected solver row offset");
        if (first == &face.face && second == &face.node && !mask) {
            mask |= 1;
            node_force = plane * reaction;
        } else if (first == &edges.lower && second == &edges.upper && !(mask & 2)) {
            mask |= 2;
            edge_force = plane * reaction;
        } else {
            throw std::runtime_error("Unexpected contact order");
        }
        return true;
    }
};

void run(double mu, bool materials, bool rebound, bool unequal) {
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
    // Node 0 is both the tip over triangle 123 and the first endpoint of
    // upper edge 04. The only contacts are the two analytical pairs.
    const ChVector3d initial[7] = {{0., 0., .125}, {-1., -1., 0.}, {1., -1., 0.}, {0., 1., 0.},
                                  {1., 0., .125}, {.375, -.625, 0.}, {.375, .375, 0.}};
    Nodes nodes;
    for (int i = 0; i < 14; ++i) {
        auto position = initial[i % 7];
        if (i >= 7)
            position.z() += (i == 7 || i == 11) ? 1. : -1.;
        nodes[i] = std::make_shared<ChNodeFEAxyz>(position);
        nodes[i]->SetMass(0.);
        nodes[i]->SetFixed(i >= 7);
        mesh->AddNode(nodes[i]);
    }
    std::array<std::shared_ptr<ChElementBar>, 7> bars;
    for (int i = 0; i < 7; ++i) {
        auto bar = std::make_shared<ChElementBar>();
        bar->SetNodes(nodes[i], nodes[i+7]);
        bar->SetArea(.25);
        bar->SetDensity(16.);
        bar->SetYoungModulus(400.);
        bar->SetRayleighDamping(1./64.);
        mesh->AddElement(bar);
        bars[i] = bar;
    }
    sys.Add(mesh);
    auto face = std::make_shared<NodeFace>(mesh.get(), nodes, mu);
    const double edge_mu = materials ? .5 - mu : mu;
    const double edge_radius = 1./16. + (materials ? 1./2048. : 0.);
    auto edges = std::make_shared<Edges>(mesh.get(), nodes, edge_mu, edge_radius, rebound, unequal);
    sys.RegisterCustomCollisionCallback(face);
    sys.RegisterCustomCollisionCallback(edges);

    int tangential = 0;
    bool separated = false;
    for (int step = 1; step <= 64; ++step) {
        nodes[0]->SetForce(step <= 32 ? ChVector3d(1., 0., -8.) : ChVector3d(0., 0., 8.));
        std::array<ChVector3d, 7> velocity, applied;
        for (int i = 0; i < 7; ++i) {
            velocity[i] = nodes[i]->GetPosDt();
            const auto axis = (nodes[i+7]->GetPos() - nodes[i]->GetPos()).GetNormalized();
            applied[i] = nodes[i]->GetForce() + axis * (step == 1 ? 0. : bars[i]->GetCurrentForce());
        }
        if (!sys.DoStepDynamics(dt))
            throw std::runtime_error("Step failed");
        auto report = std::make_shared<Report>(*face, *edges);
        sys.GetContactContainer()->ReportAllContacts(report);
        const int expected = (face->active ? 1 : 0) | (edges->active ? 2 : 0);
        if (report->mask != expected || sys.GetNumContacts() != report->count || solver->GetIterations() != 4)
            throw std::runtime_error("Unexpected contact or sweep count");
        if (step == 1 && !(report->node_force.z() > 0. && report->edge_force.z() > 0.))
            throw std::runtime_error("Both constraints must load the shared node");
        tangential |= report->tangential;
        separated |= step > 32 && !report->mask;
        std::cout << mu << ',' << step << ',' << sys.GetChTime();
        for (int i = 0; i < 7; ++i) {
            const auto impulse = dt * (applied[i] + face->weights[i] * report->node_force
                                                 + edges->weights[i] * report->edge_force);
            if (!((2. * (nodes[i]->GetPosDt() - velocity[i]) - impulse).Length() < 1e-11))
                throw std::runtime_error("Unexpected nodal impulse");
            for (const auto& v : {nodes[i]->GetPos(), nodes[i]->GetPosDt()})
                std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
        }
        std::cout << ',' << report->mask;
        for (const auto& f : {report->node_force, report->edge_force})
            std::cout << ',' << f.x() << ',' << f.y() << ',' << f.z();
        std::cout << '\n';
    }
    if (!separated || tangential != ((mu > 0. ? 1 : 0) | (edge_mu > 0. ? 2 : 0)))
        throw std::runtime_error("Unexpected friction or release");
}

int main(int argc, char** argv) {
    const std::string mode = argc == 2 ? argv[1] : "";
    std::cout << std::setprecision(17);
    for (double mu : {0., .5})
        run(mu, mode == "--materials", mode == "--rebound" || mode == "--radii", mode == "--radii");
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/mixed.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/mixed"
"$out/mixed" "${@:3}" > "$out/cpp.csv"
