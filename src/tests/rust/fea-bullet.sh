#!/usr/bin/env bash
# Usage: bash fea-bullet.sh BUILD OUT (FEA-enabled shared Chrono_core)
# OUT/cpp.csv, no header: mu, step, time, six position/velocity pairs
# in free node order, contact count, world force on upper triangle 012,
# signed gap, lower-to-upper normal, lower witness, upper witness (zeros on miss).
# OUT/envelope.csv uses the same columns for crossing edges with unequal envelopes.
# OUT/rebound.csv repeats the envelope case with restitution .75 and bounce threshold 1/128.
# OUT/bounce.csv uses the same restitution and threshold on the original zero-envelope crossing.
# OUT/manifold.csv keeps the same first 40 fields, then one 13-field
# force/gap/normal/witness group per reported contact, in solver order.
# OUT/seam.csv has seven free nodes (46 initial fields), then each group
# starts with the lower face index (0=345, 1=465) before its 13 hit fields.
# OUT/patches.csv has eight free nodes (52 initial fields) and prefixes
# each seam contact with its upper face index (0=012, 1=172).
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
#include <string>
#include <vector>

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
constexpr int faces[4][3] = {{0,1,2}, {1,7,2}, {3,4,5}, {4,6,5}};

struct Hit {
    int upper, lower;
    ChVector3d force = VNULL, normal = VNULL, low = VNULL, high = VNULL;
    double gap = 0.;
    double fn = 0., ft = 0.;
};

struct Report : ChContactContainer::ReportContactCallback {
    ChContactTriangleXYZ *upper[2], *lower[2];
    std::vector<Hit> hits;
    double max_gap = 0.;
    bool OnReportContact(const ChVector3d& a, const ChVector3d& b, const ChMatrix33<>& plane,
                         double distance, double, const ChVector3d& reaction, const ChVector3d&,
                         ChContactable* first, ChContactable* second, int offset) override {
        if ((first != upper[0] && first != upper[1]) ||
            (second != lower[0] && second != lower[1]) || offset != 3 * static_cast<int>(hits.size()))
            throw std::runtime_error("Unexpected triangle contact or solver order");
        Hit hit;
        hit.upper = first == upper[0] ? 0 : 1;
        hit.lower = second == lower[0] ? 0 : 1;
        hit.fn = reaction.x();
        hit.ft = std::hypot(reaction.y(), reaction.z());
        hit.gap = distance;
        // Bullet supplies the force on B (lower). Record the opposite
        // force and normal so the load on the upper triangle is explicit.
        hit.low = b;
        hit.high = a;
        hit.normal = -plane.GetAxisX();
        hit.force = -(plane * reaction);
        // Bullet refreshes the witnesses in single precision, so a tiny
        // penetration can have two identical points and a zero signed gap.
        // The second upper face has a corner at (.25, .25), where both
        // transverse coordinates can round by half a float spacing.
        const double witness_tolerance = hit.upper == 1 ? 3e-8 : 2e-8;
        if (!(distance <= max_gap && hit.normal.z() > 0. &&
              (a - b - distance * hit.normal).Length() < witness_tolerance))
            throw std::runtime_error("Unexpected contact witnesses");
        hits.push_back(hit);
        return true;
    }
};

void run(double mu, const std::string& mode) {
    const bool bounce = mode == "--bounce";
    const bool rebound = mode == "--rebound";
    const bool envelope = mode == "--envelope" || rebound;
    const bool patches = mode == "--patches";
    const bool seam = mode == "--seam" || patches;
    const bool manifold = mode == "--manifold" || seam;
    ChSystemNSC sys;
    if (rebound || bounce)
        sys.SetMinBounceSpeed(1./128.);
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
    const ChVector3d crossing[6] = {{-.375, 0., .125}, {.625, 0., .125}, {0., -.5, .625},
                                  {0., -.625, 0.}, {0., .375, 0.}, {-.5, 0., -.5}};
    const ChVector3d nested[6] = {{0., 0., .125}, {.25, 0., .125}, {0., .25, .125},
                                 {-1., -1., 0.}, {2., -1., 0.}, {-1., 2., 0.}};
    const ChVector3d split[8] = {{0., 0., .125}, {.25, 0., .125}, {0., .25, .125},
                                 {-1., -1., 0.}, {1.125, -1., 0.}, {-1., 1.125, 0.}, {1.125, 1.125, 0.},
                                 {.25, .25, .125}};
    const auto* initial = seam ? split : (manifold ? nested : crossing);
    const int n = patches ? 8 : (seam ? 7 : 6);
    auto is_upper = [](int i) { return i < 3 || i == 7; };
    std::vector<std::shared_ptr<ChNodeFEAxyz>> nodes(2*n);
    for (int i = 0; i < 2*n; ++i) {
        auto position = initial[i % n];
        if (envelope && is_upper(i % n))
            position.z() += 1./512.;
        if (i >= n)
            position.z() += is_upper(i - n) ? 1. : -1.;
        nodes[i] = std::make_shared<ChNodeFEAxyz>(position);
        nodes[i]->SetMass(0.);
        nodes[i]->SetFixed(i >= n);
        mesh->AddNode(nodes[i]);
    }
    std::vector<std::shared_ptr<ChElementBar>> bars(n);
    for (int i = 0; i < n; ++i) {
        auto bar = std::make_shared<ChElementBar>();
        bar->SetNodes(nodes[i], nodes[i+n]);
        bar->SetArea(.25);
        bar->SetDensity(16.);
        bar->SetYoungModulus(400.);
        bar->SetRayleighDamping(1./64.);
        mesh->AddElement(bar);
        bars[i] = bar;
    }
    const double upper_envelope = envelope ? 1./256. : 0.;
    const double lower_envelope = envelope ? 1./128. : 0.;
    std::array<std::shared_ptr<ChContactTriangleXYZ>, 4> triangles;
    auto attach = [&](std::vector<int> ids, double radius) {
        const double margin = ids.front() == 0 ? upper_envelope : lower_envelope;
        ChCollisionModel::SetDefaultSuggestedEnvelope(margin);
        auto material = std::make_shared<ChContactMaterialNSC>();
        material->SetFriction(mu);
        material->SetRestitution(rebound || bounce ? .75f : 0.f);
        auto skin = std::make_shared<ChContactSurfaceMesh>(material);
        // AddFace is private. Feed its public boundary builder triangles
        // with the live nodes. Only the bars contribute mass and stiffness.
        ChMesh boundary;
        for (int j : ids) {
            const auto& f = faces[j];
            auto face = std::make_shared<ChElementShellBST>();
            face->SetNodes(nodes[f[0]], nodes[f[1]], nodes[f[2]], nullptr, nullptr, nullptr);
            boundary.AddElement(face);
        }
        skin->AddFacesFromBoundary(boundary, radius, true);
        mesh->AddContactSurface(skin);
        if (skin->GetNumTriangles() != ids.size())
            throw std::runtime_error("Unexpected collision surface");
        for (size_t k = 0; k < ids.size(); ++k) {
            int j = ids[k];
            auto triangle = skin->GetTrianglesXYZ().at(k);
            if (triangle->GetCollisionModel()->GetEnvelope() != margin)
                throw std::runtime_error("Unexpected envelope");
            for (int i = 0; i < 3; ++i)
                if (triangle->GetNode(i) != nodes[faces[j][i]])
                    throw std::runtime_error("Unexpected winding");
            triangles[j] = triangle;
        }
    };
    if (mode == "--self") {
        attach({0, 2}, 1./16.);
    } else {
        attach(patches ? std::vector<int>{0, 1} : std::vector<int>{0}, manifold ? 1./32. : 1./16.);
        attach(seam ? std::vector<int>{2, 3} : std::vector<int>{2}, manifold ? 3./32. : 1./16.);
    }
    sys.Add(mesh);

    bool tangential = false;
    for (int step = 1; step <= 64; ++step) {
        for (int i = 0; i < n; ++i)
            if (i == 0 || (manifold && is_upper(i)))
                nodes[i]->SetForce(step <= 32 ? ChVector3d(1., 0., -8.) : ChVector3d(0., 0., 8.));
        std::vector<ChVector3d> position(n), velocity(n), applied(n);
        for (int i = 0; i < n; ++i) {
            position[i] = nodes[i]->GetPos();
            velocity[i] = nodes[i]->GetPosDt();
            const auto axis = (nodes[i+n]->GetPos() - nodes[i]->GetPos()).GetNormalized();
            applied[i] = nodes[i]->GetForce() + axis * (step == 1 ? 0. : bars[i]->GetCurrentForce());
        }
        if (!sys.DoStepDynamics(dt))
            throw std::runtime_error("Step failed");
        auto report = std::make_shared<Report>();
        report->max_gap = upper_envelope + lower_envelope;
        for (int j = 0; j < 2; ++j) {
            report->upper[j] = triangles[j].get();
            report->lower[j] = triangles[j+2].get();
        }
        sys.GetContactContainer()->ReportAllContacts(report);
        const auto& hits = report->hits;
        if (sys.GetNumContacts() != hits.size() || solver->GetIterations() != 4)
            throw std::runtime_error("Unexpected contact or sweep count");
        // The crossing has a single witness. The nested face initially
        // has one per corner, and can partially separate under load.
        bool active = step >= 2 && step <= 33;
        if (envelope)
            active = step <= (rebound ? 43 : 44);
        if (bounce)
            active = step == 2 || (step >= 6 && step <= 31 && step % 5 == 1);
        const size_t corners = patches ? 4 : (manifold ? 3 : 1);
        if ((!hits.empty()) != active || hits.size() > corners ||
            (manifold && step == 2 && hits.size() != corners))
            throw std::runtime_error("Unexpected contact timing or count");
        std::vector<ChVector3d> loads(n, VNULL);
        for (const auto& hit : hits) {
            // Predictive impulses begin while the surfaces are still apart.
            // With restitution, they keep the gap positive throughout.
            if (envelope && ((hit.gap > 0.) != (rebound || step <= 8 || step >= 34) ||
                             (step == 1 && hit.gap != 1./512.)))
                throw std::runtime_error("Unexpected envelope gap");
            const bool loaded = rebound ? (step == 5 || step == 13 || step == 14 || step == 19 ||
                                           step == 20 || step == 25 || step == 26 || step == 31 ||
                                           (step == 30 && mu == 0.))
                                        : (step <= 32 && (!envelope || step >= 5));
            if ((hit.fn > 0.) != loaded || (bounce && hit.gap >= 0.))
                throw std::runtime_error("Unexpected contact unloading");
            tangential |= hit.ft > 1e-8;
            if (!(hit.fn >= 0. && hit.ft <= mu * hit.fn + 1e-12))
                throw std::runtime_error("Invalid contact cone");
            for (int j : {hit.upper, hit.lower + 2}) {
                const auto& f = faces[j];
                double u, v;
                bool inside;
                ChVector3d projected;
                utils::PointTrianglePlaneDistance(j >= 2 ? hit.low : hit.high, position[f[0]], position[f[1]],
                                                  position[f[2]], u, v, inside, projected);
                const double sign = j >= 2 ? -1. : 1.;
                loads[f[0]] += sign * (1. - u - v) * hit.force;
                loads[f[1]] += sign * u * hit.force;
                loads[f[2]] += sign * v * hit.force;
            }
        }
        std::cout << mu << ',' << step << ',' << sys.GetChTime();
        for (int i = 0; i < n; ++i) {
            // Each free node has mass 2. The lower triangle receives the opposite
            // contact force distributed by the incoming barycentric weights.
            const auto impulse = dt * (applied[i] + loads[i]);
            if (!((2. * (nodes[i]->GetPosDt() - velocity[i]) - impulse).Length() < 1e-11))
                throw std::runtime_error("Unexpected nodal impulse");
            for (const auto& v : {nodes[i]->GetPos(), nodes[i]->GetPosDt()})
                std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
        }
        std::cout << ',' << hits.size();
        if (!manifold && hits.empty())
            std::cout << ",0,0,0,0,0,0,0,0,0,0,0,0,0";
        for (const auto& hit : hits) {
            if (patches)
                std::cout << ',' << hit.upper;
            if (seam)
                std::cout << ',' << hit.lower;
            std::cout << ',' << hit.force.x() << ',' << hit.force.y() << ',' << hit.force.z() << ',' << hit.gap;
            for (const auto& v : {hit.normal, hit.low, hit.high})
                std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
        }
        std::cout << '\n';
    }
    if (tangential != (mu > 0.))
        throw std::runtime_error("Unexpected friction");
}

int main(int argc, char** argv) {
    const std::string mode = argc == 2 ? argv[1] : "";
    std::cout << std::setprecision(17);
    for (double mu : {0., .5})
        run(mu, mode);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/bullet.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/bullet"
"$out/bullet" > "$out/cpp.csv"
"$out/bullet" --envelope > "$out/envelope.csv"
"$out/bullet" --rebound > "$out/rebound.csv"
"$out/bullet" --bounce > "$out/bounce.csv"
"$out/bullet" --manifold > "$out/manifold.csv"
"$out/bullet" --seam > "$out/seam.csv"
"$out/bullet" --patches > "$out/patches.csv"
# Grouping both crossing faces into one self-colliding surface must preserve the response.
"$out/bullet" --self | cmp - "$out/cpp.csv"
