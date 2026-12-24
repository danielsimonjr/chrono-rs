#!/usr/bin/env bash
# Usage: bash fea-seam.sh BUILD OUT (FEA-enabled shared Chrono_core)
# OUT/cpp.csv, no header: mu, step, time, five position/velocity
# pairs in free node order, face mask (left 1, right 2), left and right
# world forces on node 0, zero-filled when absent.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/seam.cpp" <<'CPP'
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
using Nodes = std::array<std::shared_ptr<ChNodeFEAxyz>, 10>;

constexpr int ids[2][3] = {{1,2,3}, {2,1,4}};

// Only interior projections contribute. The adjacent face replaces any
// out-of-face edge candidate. Insert the left face before the right.
struct Seam : ChSystem::CustomCollisionCallback {
    std::shared_ptr<ChContactMaterialNSC> material;
    ChContactSurfaceNodeCloud cloud;
    ChContactSurfaceMesh skin;
    ChContactNodeXYZ node;
    std::array<std::shared_ptr<ChContactTriangleXYZ>, 2> faces;
    ChCollisionModel surface[2], tip;
    double weights[2][5] = {};
    int mask = 0;

    Seam(ChMesh* mesh, const Nodes& nodes, double mu)
        : material(std::make_shared<ChContactMaterialNSC>()), cloud(material, mesh), skin(material, mesh),
          node(nodes[0].get(), &cloud) {
        material->SetFriction(mu);
        material->SetRestitution(0.);
        for (int i = 0; i < 2; ++i) {
            const auto& t = ids[i];
            faces[i] = std::make_shared<ChContactTriangleXYZ>(nodes[t[0]], nodes[t[1]], nodes[t[2]], &skin);
            surface[i].SetContactable(faces[i].get());
        }
        tip.SetContactable(&node);
    }

    void OnCustomCollision(ChSystem* sys) override {
        const auto& p = node.GetPos();
        mask = 0;
        bool projected = false;
        for (int i = 0; i < 2; ++i) {
            const auto& a = faces[i]->GetNode(0)->GetPos();
            const auto& b = faces[i]->GetNode(1)->GetPos();
            const auto& c = faces[i]->GetNode(2)->GetPos();
            ChCollisionInfo info;
            bool inside;
            double u, v;
            const double height = utils::PointTrianglePlaneDistance(p, a, b, c, u, v, inside, info.vpA);
            if (!inside)
                continue;
            projected = true;
            if (!(height > 0.))
                throw std::runtime_error("Expected a positive-side interior projection");
            if (height > radius)
                continue;
            mask |= 1 << i;
            weights[i][0] = 1.;
            weights[i][ids[i][0]] = -(1. - u - v);
            weights[i][ids[i][1]] = -u;
            weights[i][ids[i][2]] = -v;
            info.modelA = &surface[i];
            info.modelB = &tip;
            info.distance = height - radius;
            info.vN = Vcross(b-a, c-a).GetNormalized();
            info.vpB = p - radius * info.vN;
            sys->GetContactContainer()->AddContact(info, material, material);
        }
        if (!projected)
            throw std::runtime_error("No interior projection");
    }
};

struct Report : ChContactContainer::ReportContactCallback {
    const Seam& seam;
    std::array<ChVector3d, 2> forces{VNULL, VNULL};
    int mask = 0;
    bool tangential = false;

    explicit Report(const Seam& seam) : seam(seam) {}

    bool OnReportContact(const ChVector3d&, const ChVector3d&, const ChMatrix33<>& plane,
                         double, double, const ChVector3d& reaction, const ChVector3d&,
                         ChContactable* first, ChContactable* second, int) override {
        if (second != &seam.node)
            throw std::runtime_error("Unexpected contact orientation");
        const int i = first == seam.faces[0].get() ? 0 : 1;
        if (first != seam.faces[i].get() || (mask & (1 << i)))
            throw std::runtime_error("Unexpected face contact");
        mask |= 1 << i;
        const double ft = std::hypot(reaction.y(), reaction.z());
        tangential |= ft > 1e-8;
        if (!(reaction.x() >= 0. && ft <= seam.material->GetStaticFriction() * reaction.x() + 1e-12))
            throw std::runtime_error("Invalid contact cone");
        forces[i] = plane * reaction;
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
    const ChVector3d initial[5] = {{-1./32., 0., radius}, {0., -1., 0.}, {0., 1., 0.},
                                  {-1., 0., 0.}, {1., 0., 0.}};
    Nodes nodes;
    for (int i = 0; i < 10; ++i) {
        auto position = initial[i % 5];
        if (i >= 5)
            position.z() += i == 5 ? 1. : -1.;
        nodes[i] = std::make_shared<ChNodeFEAxyz>(position);
        nodes[i]->SetMass(0.);
        nodes[i]->SetFixed(i >= 5);
        mesh->AddNode(nodes[i]);
    }
    std::array<std::shared_ptr<ChElementBar>, 5> bars;
    for (int i = 0; i < 5; ++i) {
        auto bar = std::make_shared<ChElementBar>();
        bar->SetNodes(nodes[i], nodes[i+5]);
        bar->SetArea(.25);
        bar->SetDensity(16.);
        bar->SetYoungModulus(400.);
        bar->SetRayleighDamping(1./64.);
        mesh->AddElement(bar);
        bars[i] = bar;
    }
    sys.Add(mesh);
    auto contact = std::make_shared<Seam>(mesh.get(), nodes, mu);
    sys.RegisterCustomCollisionCallback(contact);

    bool tangential = false, separated = false, crossed = false;
    for (int step = 1; step <= 96; ++step) {
        nodes[0]->SetForce(step <= 64 ? ChVector3d(4., 0., -8.) : ChVector3d(0., 0., 8.));
        std::array<ChVector3d, 5> velocity, applied;
        for (int i = 0; i < 5; ++i) {
            velocity[i] = nodes[i]->GetPosDt();
            const auto axis = (nodes[i+5]->GetPos() - nodes[i]->GetPos()).GetNormalized();
            applied[i] = nodes[i]->GetForce() + axis * (step == 1 ? 0. : bars[i]->GetCurrentForce());
        }
        if (!sys.DoStepDynamics(dt))
            throw std::runtime_error("Step failed");
        auto report = std::make_shared<Report>(*contact);
        sys.GetContactContainer()->ReportAllContacts(report);
        const int count = (report->mask & 1) + (report->mask >> 1);
        if (report->mask != contact->mask || sys.GetNumContacts() != count || solver->GetIterations() != 4)
            throw std::runtime_error("Unexpected contact or sweep count");
        if (step == 1 && report->mask != 1)
            throw std::runtime_error("Expected initial left contact");
        crossed |= report->forces[1].Length() > 0.;
        tangential |= report->tangential;
        separated |= step > 64 && !report->mask;
        std::cout << mu << ',' << step << ',' << sys.GetChTime();
        for (int i = 0; i < 5; ++i) {
            // Each free node has mass 2. The face receives the opposite
            // contact force distributed by the incoming barycentric weights.
            const auto impulse = dt * (applied[i] + contact->weights[0][i] * report->forces[0]
                                                 + contact->weights[1][i] * report->forces[1]);
            if (!((2. * (nodes[i]->GetPosDt() - velocity[i]) - impulse).Length() < 1e-11))
                throw std::runtime_error("Unexpected nodal impulse");
            for (const auto& v : {nodes[i]->GetPos(), nodes[i]->GetPosDt()})
                std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
        }
        std::cout << ',' << report->mask;
        for (const auto& f : report->forces)
            std::cout << ',' << f.x() << ',' << f.y() << ',' << f.z();
        std::cout << '\n';
    }
    if (!crossed || !separated || tangential != (mu > 0.))
        throw std::runtime_error("Unexpected friction or release");
}

int main() {
    std::cout << std::setprecision(17);
    for (double mu : {0., .125})
        run(mu);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/seam.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/seam"
"$out/seam" > "$out/cpp.csv"
