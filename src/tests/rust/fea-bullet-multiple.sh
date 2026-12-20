#!/usr/bin/env bash
# Usage: bash fea-bullet-multiple.sh BUILD OUT (FEA-enabled shared Chrono_core)
# OUT/cpp.csv (single triangles) and OUT/compound.csv (connected quads)
# start with mu, step, time, three free-node position and
# velocity pairs and hit count. Each hit gives support ID, force on the
# upper triangle, gap, support-to-upper normal, lower and upper witnesses.
# Each support in registration order then contributes world force, world
# torque about updated center, position, rotation wxyz, speed and local spin.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/multiple.cpp" <<'CPP'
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
    int support;
    ChVector3d force = VNULL, normal = VNULL, low = VNULL, high = VNULL;
    double gap = 0.;
    double fn = 0., ft = 0.;
};

struct Report : ChContactContainer::ReportContactCallback {
    ChContactTriangleXYZ* upper;
    ChBody* lower[2];
    std::vector<Hit> hits;
    bool OnReportContact(const ChVector3d& a, const ChVector3d& b, const ChMatrix33<>& plane,
                         double distance, double, const ChVector3d& reaction, const ChVector3d&,
                         ChContactable* first, ChContactable* second, int offset) override {
        if ((first != lower[0] && first != lower[1]) || second != upper || offset != 3 * static_cast<int>(hits.size()))
            throw std::runtime_error("Unexpected contact or solver order");
        Hit hit;
        hit.support = first == lower[0] ? 0 : 1;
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

void run(double mu, bool compound) {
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
    constexpr double mass[2] = {8., 12.};
    constexpr double inertia[2] = {2., 4.};
    std::array<std::shared_ptr<ChBody>, 2> supports;
    for (int j = 0; j < 2; ++j) {
        auto ground = std::make_shared<ChTriangleMeshConnected>();
        if (compound && j == 0) {
            ground->GetCoordsVertices() = {{-1.,-1.,0.}, {1.125,-1.,0.}, {-1.,1.125,0.}, {1.125,1.125,0.}};
            ground->GetIndicesVertices() = {{0,1,2}, {1,3,2}};
        } else if (compound) {
            ground->GetCoordsVertices() = {{-1.,-1.125,0.}, {1.125,-1.125,0.}, {-1.,1.,0.}, {1.125,1.,0.}};
            ground->GetIndicesVertices() = {{0,1,3}, {0,3,2}};
        } else if (j == 0)
            ground->AddTriangle({-1.,-1.,0.}, {1.125,-1.,0.}, {-1.,1.125,0.});
        else
            ground->AddTriangle({1.125,-1.,0.}, {1.125,1.125,0.}, {-1.,1.125,0.});
        auto body = std::make_shared<ChBody>();
        body->SetMass(mass[j]);
        body->SetInertiaXX({inertia[j], inertia[j], inertia[j]});
        body->AddCollisionShape(std::make_shared<ChCollisionShapeTriangleMesh>(material, ground, false, false, 3./32.));
        // Both supports touch the deformable mesh but never each other.
        body->GetCollisionModel()->SetFamily(1);
        body->GetCollisionModel()->DisallowCollisionsWith(1);
        body->EnableCollision(true);
        sys.AddBody(body);
        supports[j] = body;
    }
    ChCollisionModel::SetDefaultSuggestedEnvelope(node_envelope);
    auto mesh = std::make_shared<ChMesh>();
    mesh->SetAutomaticGravity(false);
    constexpr int n = 3;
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
    auto triangle = skin->GetTrianglesXYZ().at(0);
    sys.Add(mesh);

    bool tangential = false;
    std::array<ChVector3d, n> witness_corners;
    for (int step = 1; step <= 64; ++step) {
        for (const auto& node : {nodes[0], nodes[1], nodes[2]})
            node->SetForce(step <= 32 ? ChVector3d(1., 0., -8.) : ChVector3d(0., 0., 8.));
        std::array<ChVector3d, n> position, velocity, applied;
        for (int i = 0; i < n; ++i) {
            position[i] = nodes[i]->GetPos();
            velocity[i] = nodes[i]->GetPosDt();
            const auto axis = (nodes[i+n]->GetPos() - nodes[i]->GetPos()).GetNormalized();
            applied[i] = nodes[i]->GetForce() + axis * (step == 1 ? 0. : bars[i]->GetCurrentForce());
        }
        std::array<ChVector3d, 2> center, speed, spin;
        std::array<ChQuaternion<>, 2> rotation;
        for (int j = 0; j < 2; ++j) {
            center[j] = supports[j]->GetPos();
            speed[j] = supports[j]->GetPosDt();
            spin[j] = supports[j]->GetAngVelLocal();
            rotation[j] = supports[j]->GetRot();
        }
        if (!sys.DoStepDynamics(dt))
            throw std::runtime_error("Step failed");
        auto report = std::make_shared<Report>();
        report->upper = triangle.get();
        auto skin_model = triangle->GetCollisionModel();
        for (int j = 0; j < 2; ++j) {
            report->lower[j] = supports[j].get();
            auto model = supports[j]->GetCollisionModel();
            if (model->GetFamily() != 1 || model->CollidesWith(1) || !model->CollidesWith(0) ||
                skin_model->GetFamily() != 0 || !skin_model->CollidesWith(1) ||
                model->GetEnvelope() != rigid_envelope || skin_model->GetEnvelope() != node_envelope)
                throw std::runtime_error("Unexpected collision filtering or envelope");
        }
        sys.GetContactContainer()->ReportAllContacts(report);
        const auto& hits = report->hits;
        if (sys.GetNumContacts() != hits.size() || solver->GetIterations() != 4)
            throw std::runtime_error("Unexpected contact or sweep count");
        std::array<ChVector3d, n> loads{};
        std::array<ChVector3d, 2> force{}, torque{}, incoming{};
        // The last support registered is reported first. Each compound
        // visits child 1 before child 0. Past step 44 only cached contacts
        // remain, with the XYZ witnesses from the last collision pass.
        if (step <= 44)
            witness_corners = position;
        int expected = step <= 44 ? 3 : 0;
        if (compound) {
            if (step <= (mu == 0. ? 44 : 45))
                expected = 6;
            else if (step <= 51)
                expected = 4;
            else if (step == 52 && mu > 0.)
                expected = 1;
        }
        if (hits.size() != expected)
            throw std::runtime_error("Unexpected contact timing");
        for (size_t k = 0; k < hits.size(); ++k) {
            const auto& hit = hits[k];
            const int j = hit.support;
            constexpr int corners[] = {0, 2, 1, 1, 2, 0};
            const int corner = compound ? corners[expected == 4 && k == 3 ? 5 : k] : (k + 1) % n;
            const int support = compound ? k < 3 : corner != 0;
            if (j != support || (hit.fn > 0.) != (step <= 32) ||
                (hit.high + hit.normal / 32. - witness_corners[corner]).Length() > 3e-8)
                throw std::runtime_error("Unexpected support, load or corner order");
            force[j] -= hit.force;
            torque[j] -= Vcross(hit.low - supports[j]->GetPos(), hit.force);
            incoming[j] -= Vcross(hit.low - center[j], hit.force);
            tangential |= hit.ft > 1e-8;
            if (!(hit.fn >= 0. && hit.ft <= mu * hit.fn + 1e-12))
                throw std::runtime_error("Invalid contact cone");
            double u, v;
            bool inside;
            ChVector3d projected;
            utils::PointTrianglePlaneDistance(hit.high, position[0], position[1], position[2],
                                              u, v, inside, projected);
            loads[0] += (1. - u - v) * hit.force;
            loads[1] += u * hit.force;
            loads[2] += v * hit.force;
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
            std::cout << ',' << hit.support << ',' << hit.force.x() << ',' << hit.force.y() << ',' << hit.force.z() << ',' << hit.gap;
            for (const auto& v : {hit.normal, hit.low, hit.high})
                std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
        }
        sys.GetContactContainer()->ComputeContactForces();
        for (int j = 0; j < 2; ++j) {
            const auto& floor = supports[j];
            const auto floor_force = floor->GetContactForce();
            const auto floor_torque = floor->GetContactTorque();
            if (!((force[j] - floor_force).Length() < 1e-11 && (torque[j] - floor_torque).Length() < 1e-11))
                throw std::runtime_error("Unexpected rigid contact resultant");
            for (const auto& v : {floor_force, floor_torque})
                std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
            // The solver uses the incoming lever arm and local angular velocities.
            const auto dp = mass[j] * (floor->GetPosDt() - speed[j]);
            const auto dl = inertia[j] * (floor->GetAngVelLocal() - spin[j]);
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
    std::cout << std::setprecision(17);
    for (double mu : {0., .5})
        run(mu, argc == 2 && std::string(argv[1]) == "--compound");
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/multiple.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/multiple"
"$out/multiple" > "$out/cpp.csv"
"$out/multiple" --compound > "$out/compound.csv"
