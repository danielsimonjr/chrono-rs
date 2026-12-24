#!/usr/bin/env bash
# Usage: bash fea-bullet-mobile-patches.sh BUILD OUT (FEA-enabled shared Chrono_core)
# OUT/cpp.csv rows begin with mu, step, time, six upper node positions and
# velocities (xyz pairs), then hit count. Each hit in solver order gives
# upper patch ID, force on patch, gap, floor-to-patch normal and witnesses
# on floor and patch. Each row ends with 19 values for the mobile floor:
# force, torque about updated center, position, rotation wxyz, speed, local spin.
# OUT/self.csv uses the same layout with stacked patches. Hit codes 0 and 1
# denote floor contact with that patch. Code 2 denotes patch 0 against 1,
# giving force on patch 1, gap, normal 0 to 1, and points on 0 and 1.
# OUT/materials.csv uses the stacked layout. Its first column is nominal
# skin friction .35, with floor friction .05. Restitution is .4 and .1.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/patches.cpp" <<'CPP'
#include <array>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "chrono/collision/ChCollisionShapeTriangleMesh.h"
#include "chrono/geometry/ChTriangleMeshConnected.h"
#include "chrono/physics/ChBody.h"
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
struct Hit {
    int pair;
    ChVector3d force = VNULL, normal = VNULL, low = VNULL, high = VNULL;
    double gap = 0.;
    double fn = 0., ft = 0.;
};

struct Report : ChContactContainer::ReportContactCallback {
    ChContactTriangleXYZ* upper[2];
    ChBody* lower;
    std::vector<Hit> hits;
    bool OnReportContact(const ChVector3d& a, const ChVector3d& b, const ChMatrix33<>& plane,
                         double distance, double, const ChVector3d& reaction, const ChVector3d&,
                         ChContactable* first, ChContactable* second, int offset) override {
        if (offset != 3 * static_cast<int>(hits.size()))
            throw std::runtime_error("Unexpected solver order");
        Hit hit;
        if (first == lower && (second == upper[0] || second == upper[1]))
            hit.pair = second == upper[0] ? 0 : 1;
        else if (first == upper[0] && second == upper[1])
            hit.pair = 2;
        else
            throw std::runtime_error("Unexpected contact pair");
        hit.fn = reaction.x();
        hit.ft = std::hypot(reaction.y(), reaction.z());
        hit.gap = distance;
        hit.low = a;
        hit.high = b;
        hit.normal = plane.GetAxisX();
        hit.force = plane * reaction;
        // Retained points can slide transversely. Their signed gap is
        // the projection onto the stored normal, not the separation norm.
        if (!(hit.normal.z() > 0. && std::abs(Vdot(b - a, hit.normal) - distance) < 1e-8))
            throw std::runtime_error("Unexpected normal gap");
        hits.push_back(hit);
        return true;
    }
};

void run(double mu, const std::string& mode) {
    const bool materials = mode == "--materials";
    const bool self = mode == "--self" || materials;
    constexpr double rigid_envelope = 1./64.;
    constexpr double node_envelope = 1./128.;
    ChSystemNSC sys;
    if (materials)
        sys.SetMinBounceSpeed(1./256.);
    ChCollisionModel::SetDefaultSuggestedEnvelope(rigid_envelope);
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

    auto floor_material = std::make_shared<ChContactMaterialNSC>();
    floor_material->SetFriction(materials ? .05f : mu);
    floor_material->SetRestitution(materials ? .1f : 0.f);
    auto skin_material = std::make_shared<ChContactMaterialNSC>();
    skin_material->SetFriction(mu);
    skin_material->SetRestitution(materials ? .4f : 0.f);
    auto ground = std::make_shared<ChTriangleMeshConnected>();
    ground->GetCoordsVertices() = {{-1.,-1.,0.}, {1.125,-1.,0.}, {-1.,1.125,0.}, {1.125,1.125,0.}};
    ground->GetIndicesVertices() = {{0,1,2}, {1,3,2}};
    auto floor = std::make_shared<ChBody>();
    floor->SetMass(8.);
    floor->SetInertiaXX({2., 2., 2.});
    floor->AddCollisionShape(std::make_shared<ChCollisionShapeTriangleMesh>(floor_material, ground, false, false, 3./32.));
    floor->EnableCollision(true);
    sys.AddBody(floor);

    ChCollisionModel::SetDefaultSuggestedEnvelope(node_envelope);
    auto mesh = std::make_shared<ChMesh>();
    mesh->SetAutomaticGravity(false);
    constexpr int n = 6;
    const ChVector3d side_by_side[n] = {{-.375, .375, .125}, {-.125, .375, .125}, {-.375, .625, .125},
                                  {.375, -.375, .15625}, {.625, -.375, .15625}, {.375, -.125, .15625}};
    const ChVector3d stacked[n] = {{0., 0., .125}, {.25, 0., .125}, {0., .25, .125},
                                   {1./32., 1./32., .1875}, {9./32., 1./32., .1875}, {1./32., 9./32., .1875}};
    const auto& initial = self ? stacked : side_by_side;
    std::array<std::shared_ptr<ChNodeFEAxyz>, 2*n> nodes;
    for (int i = 0; i < 2*n; ++i) {
        auto position = initial[i % n];
        if (i >= n)
            position.z() += 1.;
        nodes[i] = std::make_shared<ChNodeFEAxyz>(position);
        nodes[i]->SetMass(0.);
        nodes[i]->SetFixed(i >= n);
        mesh->AddNode(nodes[i]);
    }
    std::array<std::shared_ptr<ChElementBar>, n> bars;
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
    // Build collision connectivity from the live nodes without including
    // the temporary shell in the dynamic system. Only the bars carry mass.
    ChMesh boundary;
    for (int i : {0, 3}) {
        auto face = std::make_shared<ChElementShellBST>();
        face->SetNodes(nodes[i], nodes[i+1], nodes[i+2], nullptr, nullptr, nullptr);
        boundary.AddElement(face);
    }
    auto skin = std::make_shared<ChContactSurfaceMesh>(skin_material);
    skin->AddFacesFromBoundary(boundary, 1./32., true);
    mesh->AddContactSurface(skin);
    const auto& triangles = skin->GetTrianglesXYZ();
    sys.Add(mesh);

    bool tangential = false;
    int sliding = 0;
    for (int step = 1; step <= 64; ++step) {
        // In the stacked case press the upper patch more strongly so
        // its unsupported corners also reach the moving floor.
        const double lift = step <= 4 ? -8. : step <= 17 ? 24. : -20.;
        for (int i = 0; i < n; ++i) {
            if (self)
                nodes[i]->SetForce(step <= 32 ? ChVector3d(1., 0., i < 3 ? -8. : -16.) : ChVector3d(0., 0., 8.));
            else
                nodes[i]->SetForce(ChVector3d(1., 0., i < 3 ? lift : -12.));
        }
        std::array<ChVector3d, n> position, velocity, applied;
        for (int i = 0; i < n; ++i) {
            position[i] = nodes[i]->GetPos();
            velocity[i] = nodes[i]->GetPosDt();
            const auto axis = (nodes[i+n]->GetPos() - nodes[i]->GetPos()).GetNormalized();
            applied[i] = nodes[i]->GetForce() + axis * (step == 1 ? 0. : bars[i]->GetCurrentForce());
        }
        const auto center = floor->GetPos();
        const auto rotation = floor->GetRot();
        const auto speed = floor->GetPosDt();
        const auto spin = floor->GetAngVelLocal();
        if (!sys.DoStepDynamics(dt))
            throw std::runtime_error("Step failed");
        auto report = std::make_shared<Report>();
        report->lower = floor.get();
        if (floor->GetCollisionModel()->GetEnvelope() != rigid_envelope)
            throw std::runtime_error("Unexpected rigid envelope");
        for (int j = 0; j < 2; ++j) {
            report->upper[j] = triangles.at(j).get();
            if (report->upper[j]->GetCollisionModel()->GetEnvelope() != node_envelope)
                throw std::runtime_error("Unexpected nodal envelope");
            for (int k = 0; k < 3; ++k)
                if (report->upper[j]->GetNode(k) != nodes[3*j+k])
                    throw std::runtime_error("Unexpected patch order");
        }
        sys.GetContactContainer()->ReportAllContacts(report);
        const auto& hits = report->hits;
        if (sys.GetNumContacts() != hits.size() || solver->GetIterations() != 4)
            throw std::runtime_error("Unexpected contact or sweep count");
        std::array<ChVector3d, n> loads{};
        ChVector3d force = VNULL, torque = VNULL, incoming = VNULL;
        std::string order;
        int loaded = 0;
        auto distribute = [&](int base, const ChVector3d& point, const ChVector3d& load) {
            double u, v;
            bool inside;
            ChVector3d projected;
            utils::PointTrianglePlaneDistance(point, position[base], position[base+1], position[base+2],
                                              u, v, inside, projected);
            loads[base] += (1. - u - v) * load;
            loads[base+1] += u * load;
            loads[base+2] += v * load;
        };
        for (const auto& hit : hits) {
            order += char('0' + hit.pair);
            if (hit.fn > 0.)
                loaded |= 1 << hit.pair;
            if (hit.pair == 2) {
                distribute(0, hit.low, -hit.force);
                distribute(3, hit.high, hit.force);
            } else {
                distribute(3*hit.pair, hit.high, hit.force);
                force -= hit.force;
                torque -= Vcross(hit.low - floor->GetPos(), hit.force);
                incoming -= Vcross(hit.low - center, hit.force);
            }
            tangential |= hit.ft > 1e-8;
            const auto friction = (hit.pair == 2 ? skin_material : floor_material)->GetStaticFriction();
            if (hit.fn > 1e-6 && std::abs(hit.ft / hit.fn - friction) < 1e-12)
                sliding |= 1 << hit.pair;
            if (!(hit.fn >= 0. && hit.ft <= friction * hit.fn + 1e-12))
                throw std::runtime_error("Invalid contact cone");
        }
        if (!self && ((step == 8 && order != "000111") || (step == 20 && order != "111") ||
                      (step == 45 && (order != "111000" || loaded != 3))))
            throw std::runtime_error("Expected active patches to reverse order on return");
        // The self contacts occupy solver rows between the two sets of floor contacts.
        if (self && step == 1 && (order != "0002" || loaded != 5))
            throw std::runtime_error("Unexpected initial stacked contacts");
        if (self && step == 21) {
            const bool all_loaded = materials || mu == 0.;
            if (order != (all_loaded ? "000211" : "0002211") || loaded != (all_loaded ? 7 : 5))
                throw std::runtime_error("Unexpected stacked contact order or load");
        }
        std::cout << mu << ',' << step << ',' << sys.GetChTime();
        for (int i = 0; i < n; ++i) {
            // The bar contributes half of its 4 kg mass to the free node.
            const auto impulse = dt * (applied[i] + loads[i]);
            if (!((2. * (nodes[i]->GetPosDt() - velocity[i]) - impulse).Length() < 1e-11))
                throw std::runtime_error("Unexpected nodal impulse");
            for (const auto& v : {nodes[i]->GetPos(), nodes[i]->GetPosDt()})
                std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
        }
        std::cout << ',' << hits.size();
        for (const auto& hit : hits) {
            std::cout << ',' << hit.pair << ',' << hit.force.x() << ',' << hit.force.y() << ',' << hit.force.z() << ',' << hit.gap;
            for (const auto& v : {hit.normal, hit.low, hit.high})
                std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
        }
        sys.GetContactContainer()->ComputeContactForces();
        const auto floor_force = floor->GetContactForce();
        const auto floor_torque = floor->GetContactTorque();
        if (!((force - floor_force).Length() < 1e-11 && (torque - floor_torque).Length() < 1e-11))
            throw std::runtime_error("Unexpected rigid contact resultant");
        for (const auto& v : {floor_force, floor_torque})
            std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
        // The solver uses the incoming lever arm and local angular velocities.
        const auto dp = 8. * (floor->GetPosDt() - speed);
        const auto dl = 2. * (floor->GetAngVelLocal() - spin);
        if (!((dp - dt * force).Length() < 1e-11 && (dl - dt * rotation.RotateBack(incoming)).Length() < 1e-11))
            throw std::runtime_error("Unexpected floor impulse");
        const auto p = floor->GetPos();
        const auto q = floor->GetRot();
        std::cout << ',' << p.x() << ',' << p.y() << ',' << p.z()
                  << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
        for (const auto& v : {floor->GetPosDt(), floor->GetAngVelLocal()})
            std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
        std::cout << '\n';
    }
    if (materials && sliding != 7)
        throw std::runtime_error("Each material pair must reach its friction limit");
    if (tangential != (mu > 0.))
        throw std::runtime_error("Unexpected friction");
}

int main(int argc, char** argv) {
    std::cout << std::setprecision(17);
    const std::string mode = argc == 2 ? argv[1] : "";
    if (mode == "--materials")
        run(.35, mode);
    else
        for (double mu : {0., .5})
            run(mu, mode);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/patches.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/patches"
"$out/patches" > "$out/cpp.csv"
"$out/patches" --self > "$out/self.csv"
"$out/patches" --materials > "$out/materials.csv"
