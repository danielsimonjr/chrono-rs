#!/usr/bin/env bash
# Usage: bash fea-bullet-stack.sh BUILD OUT (FEA-enabled shared Chrono_core)
# OUT/cpp.csv starts with mu, step, time, three free-node position and
# velocity pairs and hit count. Pair 2 denotes the lower and upper rigid
# bodies, pair 1 the upper rigid body and the deformable triangle. Each
# pair ID precedes world force on the higher object, gap, upward normal
# and witnesses in bottom-to-top order. Both rigid bodies then contribute
# force, torque about updated center, position, rotation wxyz, speed and
# local angular velocity, starting with the lower body.
# OUT/three.csv adds another rigid triangle underneath. Its contacts
# with the middle triangle use pair ID 3, and its state comes first.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/stack.cpp" <<'CPP'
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
    ChContactTriangleXYZ* upper;
    std::vector<ChBody*> lower;
    std::vector<Hit> hits;
    bool OnReportContact(const ChVector3d& a, const ChVector3d& b, const ChMatrix33<>& plane,
                         double distance, double, const ChVector3d& reaction, const ChVector3d&,
                         ChContactable* first, ChContactable* second, int offset) override {
        if (offset != 3 * static_cast<int>(hits.size()))
            throw std::runtime_error("Unexpected solver order");
        Hit hit;
        hit.pair = 0;
        ChContactable* higher = upper;
        for (int j = lower.size() - 1; j >= 0; --j) {
            if (first == lower[j] && second == higher) {
                hit.pair = lower.size() - j;
                break;
            }
            higher = lower[j];
        }
        if (hit.pair == 0)
            throw std::runtime_error("Unexpected contact pair");
        hit.fn = reaction.x();
        hit.ft = std::hypot(reaction.y(), reaction.z());
        hit.gap = distance;
        hit.low = a;
        hit.high = b;
        hit.normal = plane.GetAxisX();
        hit.force = plane * reaction;
        if (!(hit.normal.z() > 0. && std::abs(Vdot(b-a, hit.normal) - distance) < 1e-8))
            throw std::runtime_error("Unexpected normal gap");
        hits.push_back(hit);
        return true;
    }
};

void run(double mu, int count) {
    constexpr int n = 3;
    constexpr double rigid_envelope = 1./64.;
    constexpr double node_envelope = 1./128.;
    ChSystemNSC sys;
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

    auto material = std::make_shared<ChContactMaterialNSC>();
    material->SetFriction(mu);
    material->SetRestitution(0.f);
    // Index the dimensions from the top down, but register bottom first.
    constexpr double mass[] = {12., 8., 16.};
    constexpr double inertia[] = {4., 2., 8.};
    std::vector<std::shared_ptr<ChBody>> supports;
    for (int level = count-1; level >= 0; --level) {
        auto ground = std::make_shared<ChTriangleMeshConnected>();
        const double r = level + 1.;
        ground->AddTriangle({-r,-r,0.}, {2*r,-r,0.}, {-r,2*r,0.});
        auto body = std::make_shared<ChBody>();
        body->SetMass(mass[level]);
        body->SetInertiaXX({inertia[level], inertia[level], inertia[level]});
        body->AddCollisionShape(std::make_shared<ChCollisionShapeTriangleMesh>(material, ground, false, false, 3./32.));
        if (level > 0)
            body->SetPos({0., 0., -3.*level/16.});
        body->EnableCollision(true);
        sys.AddBody(body);
        supports.push_back(body);
    }
    ChCollisionModel::SetDefaultSuggestedEnvelope(node_envelope);
    auto mesh = std::make_shared<ChMesh>();
    mesh->SetAutomaticGravity(false);
    const ChVector3d initial[n] = {{0., 0., .125}, {.25, 0., .125}, {0., .25, .125}};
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
    auto face = std::make_shared<ChElementShellBST>();
    face->SetNodes(nodes[0], nodes[1], nodes[2], nullptr, nullptr, nullptr);
    boundary.AddElement(face);
    auto skin = std::make_shared<ChContactSurfaceMesh>(material);
    skin->AddFacesFromBoundary(boundary, 1./32., true);
    mesh->AddContactSurface(skin);
    const auto& triangles = skin->GetTrianglesXYZ();
    sys.Add(mesh);

    bool tangential = false;
    for (int step = 1; step <= 64; ++step) {
        for (int i = 0; i < n; ++i)
            nodes[i]->SetForce(step <= 32 ? ChVector3d(1., 0., -8.) : ChVector3d(0., 0., 8.));
        std::array<ChVector3d, n> position, velocity, applied;
        for (int i = 0; i < n; ++i) {
            position[i] = nodes[i]->GetPos();
            velocity[i] = nodes[i]->GetPosDt();
            const auto axis = (nodes[i+n]->GetPos() - nodes[i]->GetPos()).GetNormalized();
            applied[i] = nodes[i]->GetForce() + axis * (step == 1 ? 0. : bars[i]->GetCurrentForce());
        }
        std::array<ChVector3d, 3> center, speed, spin;
        std::array<ChQuaternion<>, 3> rotation;
        for (int j = 0; j < count; ++j) {
            center[j] = supports[j]->GetPos();
            speed[j] = supports[j]->GetPosDt();
            spin[j] = supports[j]->GetAngVelLocal();
            rotation[j] = supports[j]->GetRot();
        }
        if (!sys.DoStepDynamics(dt))
            throw std::runtime_error("Step failed");
        auto report = std::make_shared<Report>();
        report->upper = triangles.at(0).get();
        for (int j = 0; j < count; ++j) {
            report->lower.push_back(supports[j].get());
            if (supports[j]->GetCollisionModel()->GetEnvelope() != rigid_envelope ||
                report->upper->GetCollisionModel()->GetEnvelope() != node_envelope)
                throw std::runtime_error("Unexpected collision envelope");
        }
        sys.GetContactContainer()->ReportAllContacts(report);
        const auto& hits = report->hits;
        const int last_node_hit = count == 2 ? 44 : 45;
        const int expected = 3 * (count - 1) + (step <= last_node_hit ? 3 : 0);
        if (sys.GetNumContacts() != hits.size() || hits.size() != expected ||
            solver->GetIterations() != 4)
            throw std::runtime_error("Unexpected contact or sweep count");
        std::array<ChVector3d, n> loads{};
        std::array<ChVector3d, 3> force{}, torque{}, incoming{};
        auto accumulate = [&](int j, const ChVector3d& point, const ChVector3d& load) {
            force[j] += load;
            torque[j] += Vcross(point - supports[j]->GetPos(), load);
            incoming[j] += Vcross(point - center[j], load);
        };
        // Each interface contributes three witnesses in bottom-up order.
        // Four sweeps leave the very first corner unloaded in the taller stack.
        for (size_t k = 0; k < hits.size(); ++k) {
            const auto& hit = hits[k];
            const bool initial_slack = count == 3 && step == 1 && k == 0;
            if (hit.pair != count - int(k / 3) || (step <= 32 && (hit.fn > 0.) == initial_slack) ||
                (hit.pair == 1 && step > 32 && hit.fn != 0.))
                throw std::runtime_error("Unexpected pair order or loading");
            const int j = count - hit.pair;
            accumulate(j, hit.low, -hit.force);
            if (hit.pair > 1) {
                accumulate(j + 1, hit.high, hit.force);
            } else {
                double u, v;
                bool inside;
                ChVector3d projected;
                utils::PointTrianglePlaneDistance(hit.high, position[0], position[1], position[2],
                                                  u, v, inside, projected);
                loads[0] += (1. - u - v) * hit.force;
                loads[1] += u * hit.force;
                loads[2] += v * hit.force;
            }
            tangential |= hit.ft > 1e-8;
            if (!(hit.fn >= 0. && hit.ft <= mu * hit.fn + 1e-12))
                throw std::runtime_error("Invalid contact cone");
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
            std::cout << ',' << hit.pair;
            std::cout << ',' << hit.force.x() << ',' << hit.force.y() << ',' << hit.force.z() << ',' << hit.gap;
            for (const auto& v : {hit.normal, hit.low, hit.high})
                std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
        }
        sys.GetContactContainer()->ComputeContactForces();
        for (int j = 0; j < count; ++j) {
            const auto& floor = supports[j];
            const auto floor_force = floor->GetContactForce();
            const auto floor_torque = floor->GetContactTorque();
            if (!((force[j] - floor_force).Length() < 1e-11 && (torque[j] - floor_torque).Length() < 1e-11))
                throw std::runtime_error("Unexpected rigid contact resultant");
            for (const auto& v : {floor_force, floor_torque})
                std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
            // The solver uses the incoming lever arm and local angular velocities.
            const int level = count - 1 - j;
            const auto dp = mass[level] * (floor->GetPosDt() - speed[j]);
            const auto dl = inertia[level] * (floor->GetAngVelLocal() - spin[j]);
            if (!((dp - dt * force[j]).Length() < 1e-11 && (dl - dt * rotation[j].RotateBack(incoming[j])).Length() < 1e-11))
                throw std::runtime_error("Unexpected floor impulse");
            const auto p = floor->GetPos();
            const auto q = floor->GetRot();
            std::cout << ',' << p.x() << ',' << p.y() << ',' << p.z()
                      << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
            for (const auto& v : {floor->GetPosDt(), floor->GetAngVelLocal()})
                std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
        }
        std::cout << '\n';
    }
    if (tangential != (mu > 0.))
        throw std::runtime_error("Unexpected friction");
}

int main(int argc, char** argv) {
    const bool three = argc == 2 && std::string(argv[1]) == "--three";
    std::cout << std::setprecision(17);
    for (double mu : {0., .5})
        run(mu, three ? 3 : 2);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/stack.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/stack"
"$out/stack" > "$out/cpp.csv"
"$out/stack" --three > "$out/three.csv"
