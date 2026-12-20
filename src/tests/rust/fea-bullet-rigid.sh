#!/usr/bin/env bash
# Usage: bash fea-bullet-rigid.sh BUILD OUT (FEA-enabled shared Chrono_core)
# OUT/cpp.csv has no header. Rows contain mu, step, time, three position
# and velocity pairs, contact count, and 13 fields per hit in solver order:
# force on the upper triangle, gap, lower-to-upper normal, lower and upper witnesses.
# Six more fields give world force and torque on the floor about its updated center.
# OUT/mobile.csv appends floor position, rotation wxyz, velocity and local spin.
# OUT/mobile-envelope.csv repeats the mobile test with unequal contact envelopes.
# OUT/mobile-bounce.csv repeats the envelope test with restitution .5 and minimum bounce speed 1/256.
# OUT/mobile-compound.csv uses two connected rigid faces with the mobile envelopes and zero bounce.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/rigid.cpp" <<'CPP'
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
    ChVector3d force = VNULL, normal = VNULL, low = VNULL, high = VNULL;
    double gap = 0.;
    double fn = 0., ft = 0.;
};

struct Report : ChContactContainer::ReportContactCallback {
    ChContactTriangleXYZ* upper;
    ChBody* lower;
    std::vector<Hit> hits;
    bool retained = false;
    double max_gap = 0.;
    double witness_tolerance = 2e-8;
    bool OnReportContact(const ChVector3d& a, const ChVector3d& b, const ChMatrix33<>& plane,
                         double distance, double, const ChVector3d& reaction, const ChVector3d&,
                         ChContactable* first, ChContactable* second, int offset) override {
        if (first != lower || second != upper || offset != 3 * static_cast<int>(hits.size()))
            throw std::runtime_error("Unexpected contact or solver order");
        Hit hit;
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
        if (!retained && !(distance <= max_gap && (b - a - distance * hit.normal).Length() < witness_tolerance))
            throw std::runtime_error("Unexpected contact witnesses");
        hits.push_back(hit);
        return true;
    }
};

void run(double mu, const std::string& mode) {
    const bool bounce = mode == "--mobile-bounce";
    const bool compound = mode == "--mobile-compound";
    const bool envelope = mode == "--mobile-envelope" || bounce || compound;
    const bool mobile = mode == "--mobile" || envelope;
    const double rigid_envelope = envelope ? 1./64. : 0.;
    const double node_envelope = envelope ? 1./128. : 0.;
    ChSystemNSC sys;
    if (bounce)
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

    auto material = std::make_shared<ChContactMaterialNSC>();
    material->SetFriction(mu);
    material->SetRestitution(bounce ? .5f : 0.f);
    auto ground = std::make_shared<ChTriangleMeshConnected>();
    if (compound) {
        ground->GetCoordsVertices() = {{-1.,-1.,0.}, {1.125,-1.,0.}, {-1.,1.125,0.}, {1.125,1.125,0.}};
        ground->GetIndicesVertices() = {{0,1,2}, {1,3,2}};
    } else {
        ground->AddTriangle({-1., -1., 0.}, {2., -1., 0.}, {-1., 2., 0.});
    }
    auto floor = std::make_shared<ChBody>();
    floor->SetFixed(!mobile);
    floor->SetMass(8.);
    floor->SetInertiaXX({2., 2., 2.});
    floor->AddCollisionShape(std::make_shared<ChCollisionShapeTriangleMesh>(material, ground, !mobile, false, 3./32.));
    floor->EnableCollision(true);
    sys.AddBody(floor);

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

    std::array<Hit, n> last{};
    std::array<ChVector3d, n> local_floor{};
    bool tangential = false;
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
        const auto center = floor->GetPos();
        const auto rotation = floor->GetRot();
        const auto speed = floor->GetPosDt();
        const auto spin = floor->GetAngVelLocal();
        if (!sys.DoStepDynamics(dt))
            throw std::runtime_error("Step failed");
        // Check the registered models after binding to the Bullet system.
        if (floor->GetCollisionModel()->GetEnvelope() != rigid_envelope ||
            triangle->GetCollisionModel()->GetEnvelope() != node_envelope)
            throw std::runtime_error("Unexpected envelope");
        auto report = std::make_shared<Report>();
        report->retained = compound && step >= 44;
        report->max_gap = rigid_envelope + node_envelope;
        report->upper = triangle.get();
        report->lower = floor.get();
        // Refreshing the floor witness through a rotating single-precision
        // transform adds a second rounding error to the separation check.
        if (mobile)
            report->witness_tolerance = bounce ? 7e-8 : 6e-8;
        sys.GetContactContainer()->ReportAllContacts(report);
        const auto& hits = report->hits;
        if (sys.GetNumContacts() != hits.size() || solver->GetIterations() != 4)
            throw std::runtime_error("Unexpected contact or sweep count");
        const bool active = envelope ? step <= 43 : (step >= 2 && step <= 33);
        if (compound && hits.size() != (step <= 44 ? 3 : step <= 48 ? 1 : 0))
            throw std::runtime_error("Unexpected compound contact count");
        if (!compound && ((!hits.empty()) != active || ((!mobile || envelope) && active && hits.size() != n)))
            throw std::runtime_error("Unexpected collision timing");
        std::array<ChVector3d, n> loads{};
        ChVector3d force = VNULL, torque = VNULL, incoming = VNULL;
        // The compound dispatches rigid face 132 (corners 1,2)
        // before face 012 (corner 0). Only corner 0 persists after step 44.
        int corner = 0;
        for (size_t i = 0; i < hits.size(); ++i) {
            const auto& hit = hits[i];
            const auto point = hit.high + hit.normal / 32.;
            if (compound) {
                corner = hits.size() == 1 ? 0 : (i + 1) % n;
                const auto local = rotation.RotateBack(hit.low + rigid_envelope * hit.normal - center);
                if ((local.x() + local.y() > .125) != (corner != 0))
                    throw std::runtime_error("Unexpected rigid face");
                if (report->retained) {
                    // The XYZ proxy is stationary in collision space. Bullet
                    // refreshes only the rigid witness from its local coordinates.
                    if (!(hit.gap > report->max_gap && hit.high == last[corner].high &&
                          hit.normal == last[corner].normal && (local - local_floor[corner]).Length() < 6e-8))
                        throw std::runtime_error("Unexpected retained compound witness");
                } else {
                    last[corner] = hit;
                    local_floor[corner] = local;
                }
            } else {
                while (corner < n && (point - position[corner]).Length() > 3e-8)
                    ++corner;
            }
            if (corner == n || (!report->retained && (point - position[corner]).Length() > 3e-8) ||
                (!bounce && (hit.fn > 0.) != (step <= 32)))
                throw std::runtime_error("Unexpected load or corner order");
            if (envelope && ((step == 1 && hit.gap != 0.) || (step > 32 && hit.gap < 0.)))
                throw std::runtime_error("Unexpected envelope gap");
            if (bounce && step == 1) {
                // Evaluate relative speed on the same incoming contact row
                // before and after projection. The floor starts at rest.
                const auto free_speed = velocity[corner] + dt * applied[corner] / 2.;
                const auto floor_speed = floor->GetPosDt() + Vcross(floor->GetAngVelLocal(), hit.low);
                const auto relative = nodes[corner]->GetPosDt() - floor_speed;
                const double approach = Vdot(free_speed, hit.normal);
                const double rebound = Vdot(relative, hit.normal);
                // Four sweeps leave a small residual in the coupled corners.
                if (!(approach < -1./256. && rebound > 0. && std::abs(rebound + .5 * approach) < 1e-5))
                    throw std::runtime_error("Unexpected rebound speed");
            }
            ++corner;
            force -= hit.force;
            torque -= Vcross(hit.low - floor->GetPos(), hit.force);
            incoming -= Vcross(hit.low - center, hit.force);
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
            std::cout << ',' << hit.force.x() << ',' << hit.force.y() << ',' << hit.force.z() << ',' << hit.gap;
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
        if (mobile) {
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
        }
        std::cout << '\n';
    }
    if (tangential != (mu > 0.))
        throw std::runtime_error("Unexpected friction");
}

int main(int argc, char** argv) {
    std::cout << std::setprecision(17);
    for (double mu : {0., .5})
        run(mu, argc == 2 ? argv[1] : "");
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/rigid.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/rigid"
"$out/rigid" > "$out/cpp.csv"
"$out/rigid" --mobile > "$out/mobile.csv"
"$out/rigid" --mobile-envelope > "$out/mobile-envelope.csv"
"$out/rigid" --mobile-bounce > "$out/mobile-bounce.csv"
"$out/rigid" --mobile-compound > "$out/mobile-compound.csv"
