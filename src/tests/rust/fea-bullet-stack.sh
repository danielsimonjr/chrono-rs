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
# OUT/self.csv adds three free nodes on a second patch above two rigid
# bodies. The patch ID follows each pair ID (zero for rigid contact).
# Pair 3 now denotes patch 0 acting on patch 1.
# OUT/compound.csv uses the two-body format with a split lower quad.
# OUT/compounds.csv splits both supports along opposite diagonals.
# OUT/margins.csv gives each split support and the skin its own sweep
# radius and collision envelope while keeping both interfaces tangent.
# OUT/filtered.csv uses the three-body format. Only the bottom body
# excludes the middle body, so the other interfaces should match cpp.csv.
# OUT/live.csv changes that mask before steps 9, 13, 25 and 29.
# Pair order follows the solver, with normals always oriented upwards.
# OUT/faces.csv uses the self layout but patch 1 excludes only the upper
# rigid triangle. Contact with the other deformable patch stays enabled.
# OUT/face-live.csv enables the excluded pair for steps 17 through 26.
# OUT/face-materials.csv assigns distinct materials to the two patches
# on one skin. Column 0 records the nominal rigid friction.
# OUT/face-margins.csv also sets a sweep radius and envelope per patch.
# OUT/seam.csv uses the self format with four free nodes. Patches 012
# and 132 share an edge on one contact surface.
# OUT/seam-margins.csv combines the shared edge with the face-margins
# materials and sweeps. Node heights give tangency at each owned vertex.
# OUT/fixed.csv uses the compound layout but fixes the lower split quad.
# OUT/kinematic.csv approximates a prescribed 1/8 m/s translation by giving
# the free split quad mass and principal inertias of 1e24 to suppress recoil.
# OUT/rotating.csv uses the same heavy quad spinning at 1/8 rad/s about Z.
# OUT/compliance.csv adds normal and tangential compliance to the fixed case.
# OUT/cohesion.csv uses the fixed support and a tensile impulse limit
# of 1/8 N s. The lift increases to 32 N per node after step 48.
# OUT/resistance.csv appends the world couple on the higher object
# to each fixed-case hit. Body torque records the force moment alone.
# OUT/linked.csv appends the extra node's position, velocity and the
# ChLinkNodeNode reaction force on the first skin node to the cpp layout.
# OUT/resistance-linked.csv adds the same nine trailing link fields
# to resistance.csv, retaining its fixed support and 17 fields per hit.
# OUT/point-mass.csv uses the linked layout but replaces the duplicate
# bar and anchor with a free 2 kg point mass on the same link.
# OUT/live-mass.csv changes the same node to 4 kg before step 9 and
# 1 kg before step 25, preserving the incoming velocity on each edit.
# OUT/velocity.csv uses the point-mass case with imposed velocity changes
# before steps 1 and 9 on the point mass and step 25 on the tied skin node.
# OUT/pin.csv stops and fixes the point mass at its current position
# before step 9 and releases it before step 25.
# OUT/retain.csv fixes and releases the same point mass without clearing
# the velocity at the end of step 8.
# OUT/position.csv lifts node 1 before step 9 and returns it to its
# original position before step 13, keeping its velocity and bar rest length.
# OUT/relax.csv resets nodal reference positions and velocities before
# step 17 of the point-mass case, keeping the initialized bar properties.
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

#include "chrono/collision/ChCollisionShapeConnectedTriangle.h"
#include "chrono/collision/ChCollisionShapeTriangleMesh.h"
#include "chrono/geometry/ChTriangleMeshConnected.h"
#include "chrono/physics/ChBody.h"
#include "chrono/fea/ChContactSurfaceMesh.h"
#include "chrono/fea/ChElementBar.h"
#include "chrono/fea/ChElementShellBST.h"
#include "chrono/fea/ChLinkNodeNode.h"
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
    int pair = 0, patch = 0;
    ChVector3d couple = VNULL, force = VNULL, normal = VNULL, low = VNULL, high = VNULL;
    double gap = 0.;
    double fn = 0., ft = 0.;
};

struct Report : ChContactContainer::ReportContactCallback {
    ChContactTriangleXYZ* upper[2]{};
    std::vector<ChBody*> lower;
    std::vector<Hit> hits;
    bool resistance = false;
    int next_offset = 0;
    bool reverse_bottom = false;
    bool OnReportContact(const ChVector3d& a, const ChVector3d& b, const ChMatrix33<>& plane,
                         double distance, double, const ChVector3d& reaction, const ChVector3d& torque,
                         ChContactable* first, ChContactable* second, int offset) override {
        if (offset != next_offset)
            throw std::runtime_error("Unexpected solver order");
        Hit hit;
        bool reverse = false;
        if (first == upper[0] && second == upper[1]) {
            hit.pair = 3;
            hit.patch = 1;
        } else if (first == lower.back() && (second == upper[0] || second == upper[1])) {
            hit.pair = 1;
            hit.patch = second == upper[0] ? 0 : 1;
        } else if (reverse_bottom && first == lower[1] && second == lower[0]) {
            hit.pair = 3;
            reverse = true;
        } else {
            for (size_t j = 0; j + 1 < lower.size(); ++j)
                if ((!reverse_bottom || j != 0) && first == lower[j] && second == lower[j+1])
                    hit.pair = lower.size() - j;
        }
        if (hit.pair == 0)
            throw std::runtime_error("Unexpected contact pair");
        next_offset += resistance && hit.pair == 2 ? 6 : 3;
        hit.couple = plane * torque;
        hit.fn = reaction.x();
        hit.ft = std::hypot(reaction.y(), reaction.z());
        hit.gap = distance;
        hit.low = a;
        hit.high = b;
        hit.normal = plane.GetAxisX();
        hit.force = plane * reaction;
        if (reverse) {
            hit.low = b;
            hit.high = a;
            hit.normal = -hit.normal;
            hit.force = -hit.force;
            hit.couple = -hit.couple;
        }
        if (!(hit.normal.z() > 0. && std::abs(Vdot(hit.high-hit.low, hit.normal) - distance) < 1e-8))
            throw std::runtime_error("Unexpected normal gap");
        hits.push_back(hit);
        return true;
    }
};

enum class Split { None, Lower, Both };

template<int n>
void run(double mu, const std::string& mode) {
    constexpr bool seam = n == 4;
    constexpr bool self = n == 6;
    constexpr int patches = n == 3 ? 1 : 2;
    constexpr int ids[2][3] = {{0, 1, 2}, {seam ? 1 : 3, seam ? 3 : 4, seam ? 2 : 5}};
    const bool face_margins = mode == "--face-margins" || mode == "--seam-margins";
    const bool materials = mode == "--face-materials" || face_margins;
    const bool face_live = mode == "--face-live";
    const bool faces = mode == "--faces" || face_live;
    const bool filtered = mode == "--filtered";
    const bool live = mode == "--live";
    const int count = mode == "--three" || filtered || live ? 3 : 2;
    const int active = filtered ? 2 : count;
    const bool margins = mode == "--margins";
    const bool compliant = mode == "--compliance";
    const bool cohesive = mode == "--cohesion";
    const bool live_mass = mode == "--live-mass";
    const bool set_velocity = mode == "--velocity";
    const bool retain = mode == "--retain";
    const bool pin = retain || mode == "--pin";
    const bool set_position = mode == "--position";
    const bool relax = mode == "--relax";
    const bool point_mass = relax || set_position || pin || set_velocity || live_mass || mode == "--point-mass";
    const bool linked = point_mass || mode == "--linked" || mode == "--resistance-linked";
    const bool resistance = mode == "--resistance" || mode == "--resistance-linked";
    const bool fixed = mode == "--fixed" || compliant || cohesive || resistance;
    const bool rotating = mode == "--rotating";
    const bool kinematic = rotating || mode == "--kinematic";
    const ChVector3d drift(rotating ? 0. : 1./8., 0., 0.);
    const ChVector3d omega(0., 0., rotating ? 1./8. : 0.);
    const Split split = fixed || kinematic || mode == "--compound" ? Split::Lower :
                        (mode == "--compounds" || margins) ? Split::Both : Split::None;
    const double rigid_envelope[] = {1./64., margins ? 1./128. : 1./64., 1./64.};
    const double rigid_sweep[] = {margins ? 1./16. : 3./32., margins ? 1./8. : 3./32., 3./32.};
    const double node_envelope[] = {margins || face_margins ? 1./256. : 1./128., 1./128.};
    const double node_sweep = margins ? 3./64. : 1./32.;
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

    auto material = std::make_shared<ChContactMaterialNSC>();
    material->SetFriction(mu);
    const double cohesion = cohesive ? 1./8. : 0.;
    material->SetCohesion(cohesion);
    if (resistance) {
        material->SetRollingFriction(1.f/32);
        material->SetSpinningFriction(1.f/64);
    }
    if (compliant) {
        material->SetCompliance(1.f/32768);
        material->SetComplianceT(1.f/65536);
        material->SetDampingF(1.f/64);
    }
    material->SetRestitution(materials ? .25f : 0.f);
    if (materials)
        sys.SetMinBounceSpeed(1./256.);
    // Index the dimensions from the top down, but register bottom first.
    const double mass[] = {12., kinematic ? 1e24 : 8., 16.};
    const double inertia[] = {4., kinematic ? 1e24 : 2., 8.};
    std::vector<std::shared_ptr<ChBody>> supports;
    for (int level = count-1; level >= 0; --level) {
        auto ground = std::make_shared<ChTriangleMeshConnected>();
        if (split != Split::None && level == 1) {
            // Offset the lower seam to avoid passing through upper quad corners.
            const double hi = split == Split::Both ? 2.5 : 3.;
            ground->GetCoordsVertices() = {{-3.,-3.,0.}, {hi,-3.,0.}, {-3.,hi,0.}, {hi,hi,0.}};
            ground->GetIndicesVertices() = {{0,1,2}, {1,3,2}};
        } else if (split == Split::Both) {
            ground->GetCoordsVertices() = {{-1.,-1.125,0.}, {1.125,-1.125,0.}, {-1.,1.,0.}, {1.125,1.,0.}};
            ground->GetIndicesVertices() = {{0,1,3}, {0,3,2}};
        } else {
            const double r = level + 1.;
            ground->AddTriangle({-r,-r,0.}, {2*r,-r,0.}, {-r,2*r,0.});
        }
        ChCollisionModel::SetDefaultSuggestedEnvelope(rigid_envelope[level]);
        auto body = std::make_shared<ChBody>();
        if (fixed && level == 1)
            body->SetFixed(true);
        if (kinematic && level == 1) {
            body->SetPosDt(drift);
            body->SetAngVelLocal(omega);
        }
        body->SetMass(mass[level]);
        body->SetInertiaXX({inertia[level], inertia[level], inertia[level]});
        body->AddCollisionShape(std::make_shared<ChCollisionShapeTriangleMesh>(material, ground, false, false,
                                                                             rigid_sweep[level]));
        double z = .125 - node_sweep - rigid_sweep[0];
        for (int i = 1; i <= level; ++i)
            z -= rigid_sweep[i-1] + rigid_sweep[i];
        body->SetPos({0., 0., z});
        if (faces && level == 0) {
            body->GetCollisionModel()->SetFamily(1);
        } else if ((filtered || live) && level == 2) {
            body->GetCollisionModel()->SetFamily(1);
            if (filtered)
                body->GetCollisionModel()->DisallowCollisionsWith(2);
        } else if ((filtered || live) && level == 1) {
            body->GetCollisionModel()->SetFamily(2);
        }
        body->EnableCollision(true);
        sys.AddBody(body);
        supports.push_back(body);
    }
    ChCollisionModel::SetDefaultSuggestedEnvelope(node_envelope[0]);
    auto mesh = std::make_shared<ChMesh>();
    mesh->SetAutomaticGravity(false);
    const ChVector3d initial[6] = {{0., 0., .125}, {.25, 0., .125}, {0., .25, .125},
                                   {1./32., 1./32., .1875}, {9./32., 1./32., .1875}, {1./32., 9./32., .1875}};
    std::array<std::shared_ptr<ChNodeFEAxyz>, 2*n+2> nodes;
    for (int i = 0; i < 2*n; ++i) {
        auto position = seam && i % n == 3 ? ChVector3d(.25, .25, .125) : initial[i % n];
        // Preserve tangency to the rigid support and between the two patches.
        if (face_margins)
            position.z() += seam && i % n == 3 ? 1./128. : -1./128.;
        if (i >= n)
            position.z() += 1.;
        nodes[i] = std::make_shared<ChNodeFEAxyz>(position);
        nodes[i]->SetMass(0.);
        nodes[i]->SetFixed(i >= n);
        mesh->AddNode(nodes[i]);
    }
    auto add_bar = [&](int i, int j) {
        auto bar = std::make_shared<ChElementBar>();
        bar->SetNodes(nodes[i], nodes[j]);
        bar->SetArea(.25);
        bar->SetDensity(16.);
        bar->SetYoungModulus(400.);
        bar->SetRayleighDamping(1./64.);
        mesh->AddElement(bar);
        return bar;
    };
    std::array<std::shared_ptr<ChElementBar>, n> bars;
    for (int i = 0; i < n; ++i)
        bars[i] = add_bar(i, i+n);
    // Build collision connectivity from the live nodes without including
    // the temporary shell in the dynamic system. Only the bars carry mass.
    auto skin = std::make_shared<ChContactSurfaceMesh>(material);
    auto add_faces = [&](int start, int end, double sweep) {
        ChMesh boundary;
        for (int i = start; i < end; ++i) {
            const auto& tri = ids[i];
            auto face = std::make_shared<ChElementShellBST>();
            face->SetNodes(nodes[tri[0]], nodes[tri[1]], nodes[tri[2]], nullptr, nullptr, nullptr);
            boundary.AddElement(face);
        }
        skin->AddFacesFromBoundary(boundary, sweep, true);
    };
    if (materials) {
        if (seam)
            add_faces(0, patches, node_sweep);
        for (int patch = 0; patch < 2; ++patch) {
            auto local = std::make_shared<ChContactMaterialNSC>();
            local->SetFriction(patch == 0 ? .05f : .5f);
            local->SetRestitution(patch == 0 ? .6f : .1f);
            skin->GetMaterialSurface() = local;
            ChCollisionModel::SetDefaultSuggestedEnvelope(node_envelope[patch]);
            const double sweep = face_margins ? (patch == 0 ? 3./128. : 5./128.) : node_sweep;
            if (seam) {
                // Preserve the original live node pointers, wing vertices and
                // ownership computed over both faces before registering them.
                auto model = skin->GetTrianglesXYZ().at(patch)->GetCollisionModel();
                auto old = std::dynamic_pointer_cast<ChCollisionShapeConnectedTriangle>(
                    model->GetShapeInstance(0).shape);
                if (!old)
                    throw std::runtime_error("Missing connected triangle");
                model->Clear();
                model->SetEnvelope(node_envelope[patch]);
                model->AddShape(std::make_shared<ChCollisionShapeConnectedTriangle>(
                    local, old->V1, old->V2, old->V3, old->eP1, old->eP2, old->eP3,
                    old->ownsV1, old->ownsV2, old->ownsV3, old->ownsE1, old->ownsE2, old->ownsE3, sweep));
            } else {
                add_faces(patch, patch+1, sweep);
            }
        }
    } else {
        add_faces(0, patches, node_sweep);
    }
    mesh->AddContactSurface(skin);
    const auto& triangles = skin->GetTrianglesXYZ();
    if (faces) {
        auto model = triangles.at(1)->GetCollisionModel();
        model->SetFamily(2);
        model->DisallowCollisionsWith(1);
    }
    auto& extra = nodes[2*n];
    auto& anchor = nodes[2*n+1];
    std::shared_ptr<ChElementBar> extra_bar;
    std::shared_ptr<ChLinkNodeNode> link;
    if (linked) {
        // Both variants have the same free mass. Only node 0 carries the applied load.
        extra = std::make_shared<ChNodeFEAxyz>(initial[0]);
        extra->SetMass(point_mass ? 2. : 0.);
        mesh->AddNode(extra);
        if (!point_mass) {
            anchor = std::make_shared<ChNodeFEAxyz>(nodes[n]->GetPos());
            anchor->SetMass(0.);
            anchor->SetFixed(true);
            mesh->AddNode(anchor);
            extra_bar = add_bar(2*n, 2*n+1);
        }
    }
    sys.Add(mesh);
    if (linked) {
        link = std::make_shared<ChLinkNodeNode>();
        if (!link->Initialize(nodes[0], extra))
            throw std::runtime_error("Unable to tie the extra node");
        sys.AddLink(link);
    }

    bool tangential = false;
    bool saturated[2]{};
    bool above_low_limit = false;
    for (int step = 1; step <= 64; ++step) {
        if (relax && step == 17) {
            mesh->Relax();
            for (int i = 0; i <= 2*n; ++i) {
                const auto& xyz = nodes[i];
                if (xyz->GetX0() != xyz->GetPos() || xyz->GetPosDt() != VNULL || xyz->GetPosDt2() != VNULL)
                    throw std::runtime_error("Unexpected relaxed node state");
            }
            for (const auto& bar : bars)
                if (bar->GetMass() != 4. || bar->GetRestLength() != 1. || bar->GetCurrentForce() != 0.)
                    throw std::runtime_error("Unexpected relaxed bar properties");
        }
        if (set_position && (step == 9 || step == 13)) {
            nodes[1]->SetPos({.25, 0., step == 9 ? .25 : .125});
            if (nodes[1]->GetX0() != initial[1])
                throw std::runtime_error("Position edit changed the reference state");
        }
        if (set_velocity) {
            if (step == 1)
                extra->SetPosDt({1./64., 0., -1./64.});
            if (step == 9)
                extra->SetPosDt({0., 1./64., -1./64.});
            if (step == 25)
                nodes[0]->SetPosDt({1./64., 0., -1./64.});
        }
        const bool pinned = pin && step >= 9 && step < 25;
        if (pin && (step == 9 || step == 25)) {
            if (pinned && !retain)
                extra->SetPosDt(VNULL);
            extra->SetFixed(pinned);
            // Refresh the mesh DOF count and solver offsets after toggling the node.
            sys.Setup();
        }
        const auto extra_position = linked ? extra->GetPos() : VNULL;
        const auto extra_velocity = linked ? extra->GetPosDt() : VNULL;
        const double extra_mass = live_mass && step >= 9 ? (step < 25 ? 4. : 1.) : 2.;
        if (live_mass && (step == 9 || step == 25))
            extra->SetMass(extra_mass);
        if (face_live && (step == 17 || step == 27))
            triangles[1]->GetCollisionModel()->SetFamilyMask(step == 17 ? 0x7fff : 0x7ffd);
        const bool excluded = filtered || (live && ((step >= 9 && step < 13) || (step >= 25 && step < 29)));
        if (live && (step == 9 || step == 25))
            supports[0]->GetCollisionModel()->SetFamilyMask(0x7ffb);
        if (live && (step == 13 || step == 29))
            supports[0]->GetCollisionModel()->SetFamilyMask(0x7fff);
        for (int i = 0; i < n; ++i)
            nodes[i]->SetForce(step <= 32 ? ChVector3d(1., 0., self && i >= 3 ? -16. : -8.) :
                                          ChVector3d(0., 0., cohesive && step > 48 ? 32. : 8.));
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
        const auto extra_load = extra_bar && step > 1 ?
            (anchor->GetPos() - extra->GetPos()).GetNormalized() * extra_bar->GetCurrentForce() : VNULL;
        if (!sys.DoStepDynamics(dt))
            throw std::runtime_error("Step failed");
        auto report = std::make_shared<Report>();
        if (linked)
            report->next_offset = 3;
        for (int i = 0; i < patches; ++i) {
            report->upper[i] = triangles.at(i).get();
            if (report->upper[i]->GetCollisionModel()->GetEnvelope() != node_envelope[i])
                throw std::runtime_error("Unexpected nodal envelope");
            for (int k = 0; k < 3; ++k)
                if (report->upper[i]->GetNode(k) != nodes[ids[i][k]])
                    throw std::runtime_error("Unexpected patch order");
        }
        for (int j = 0; j < count; ++j) {
            report->lower.push_back(supports[j].get());
            if (supports[j]->GetCollisionModel()->GetEnvelope() != rigid_envelope[count-1-j])
                throw std::runtime_error("Unexpected collision envelope");
        }
        if (filtered || live) {
            auto bottom = supports[0]->GetCollisionModel();
            auto middle = supports[1]->GetCollisionModel();
            if (bottom->GetFamily() != 1 || middle->GetFamily() != 2 ||
                bottom->CollidesWith(2) == excluded || !middle->CollidesWith(1) ||
                !bottom->CollidesWith(0) || !middle->CollidesWith(0))
                throw std::runtime_error("Unexpected collision families");
        }
        if (filtered) {
            const auto& free = supports[0];
            if (free->GetPos() != ChVector3d(0., 0., -3./8.) || free->GetPosDt() != VNULL ||
                free->GetRot() != QUNIT || free->GetAngVelLocal() != VNULL)
                throw std::runtime_error("Filtered body moved");
        }
        // Rebinding the bottom proxy swaps the pair orientation in Bullet.
        report->resistance = resistance;
        report->reverse_bottom = live && step >= 13;
        sys.GetContactContainer()->ReportAllContacts(report);
        const auto& hits = report->hits;
        if (sys.GetNumContacts() != hits.size() || solver->GetIterations() != 4)
            throw std::runtime_error("Unexpected contact or sweep count");
        if (faces) {
            const bool enabled = face_live && step >= 17 && step < 27;
            auto top = supports[1]->GetCollisionModel();
            auto first = triangles[0]->GetCollisionModel();
            auto second = triangles[1]->GetCollisionModel();
            if (top->GetFamily() != 1 || first->GetFamily() != 0 || second->GetFamily() != 2 ||
                !top->CollidesWith(2) || second->CollidesWith(1) != enabled ||
                !first->CollidesWith(2) || !second->CollidesWith(0))
                throw std::runtime_error("Unexpected patch masks");
            std::string order;
            for (const auto& hit : hits) {
                order += char('0' + hit.pair);
                order += char('0' + hit.patch);
                if (step <= (face_live ? 16 : 20) && hit.fn <= 0.)
                    throw std::runtime_error("Expected simultaneous loading");
            }
            std::string expected = "202020";
            if (face_live) {
                if (step <= 42)
                    expected += "101010";
                // Rebinding puts the newly enabled pair before the self pair.
                if (enabled)
                    expected += "1111";
                expected += mu > 0. && step >= 44 ? "3131" : "31";
            } else {
                if (step <= (mu == 0. ? 43 : 39))
                    expected += "101010";
                else if (step <= 42)
                    expected += "1010";
                expected += mu > 0. && step >= 21 && step <= 53 ? "3131" : "31";
            }
            if (order != expected)
                throw std::runtime_error("Unexpected face-filter contact order");
        } else if (seam) {
            // Only the first patch owns corners 1 and 2 on the shared edge.
            const int corners = face_margins ? (step <= 42 ? 4 : step == 43 ? 2 : 0) :
                                step <= 43 ? 4 : (mu > 0. && step == 44 ? 1 : 0);
            if (hits.size() != 3 + corners)
                throw std::runtime_error("Unexpected seam contact timing");
            for (int k = 0; k < 3; ++k)
                if (hits[k].pair != 2)
                    throw std::runtime_error("Unexpected seam support order");
            for (int k = 0; k < corners; ++k) {
                const auto& hit = hits[3+k];
                const int corner = (hit.high.x() > .125 ? 1 : 0) + (hit.high.y() > .125 ? 2 : 0);
                const int owner = corners == 2 && k == 1 ? 3 : k;
                if (hit.pair != 1 || hit.patch != (owner == 3) || corner != owner ||
                    (!materials && (hit.fn > 0.) != (step <= 32)))
                    throw std::runtime_error("Unexpected seam corner ownership or load");
            }
        } else if (self) {
            // A later rigid contact with patch 1 follows the self pair.
            std::string order;
            for (const auto& hit : hits) {
                order += char('0' + hit.pair);
                order += char('0' + hit.patch);
                if (!face_margins && step >= 29 && step <= 32 && hit.fn <= 0.)
                    throw std::runtime_error("Missing simultaneous load");
            }
            std::string expected = step <= (face_margins ? 41 : 42) ? "20202010101031" : "20202031";
            if (step >= (face_margins ? 12 : 16) && step <= 41)
                expected += "1111";
            if (order != expected)
                throw std::runtime_error("Unexpected stacked patch contact order");
        } else if (split == Split::Both) {
            // Only the uniform-margin case retains a lone corner on step 52.
            const int last_full = margins && mu == 0. ? 50 : 51;
            const bool lone_corner = !margins && step == 52 && mu > 0.;
            const int xyz = step <= last_full ? 3 : (lone_corner ? 1 : 0);
            if (hits.size() != 4 + xyz)
                throw std::runtime_error("Unexpected two-quad contact timing");
        } else if (live) {
            std::string order;
            for (const auto& hit : hits)
                order += char('0' + hit.pair);
            const std::string expected = step <= 8 ? "333222111" : excluded ? "111222" :
                                         step <= 45 ? "111222333" : "222333";
            if (order != expected)
                throw std::runtime_error("Unexpected order after mask change");
        } else if (relax) {
            // The rigid bodies keep moving while the skin comes to rest.
            // Its three corners therefore unload and re-engage in stages.
            const int corners = step <= 44 ? 3 : step == 45 && mu > 0. ? 2 : step <= 51 ? 1 : 0;
            if (hits.size() != 3 + corners)
                throw std::runtime_error("Unexpected relaxed contact timing");
            for (size_t k = 0; k < hits.size(); ++k) {
                const bool loaded = step <= 16 || (step >= 22 && step <= 31 && k != 3) ||
                                    step == 32 || (step == 33 && k == 3);
                if (hits[k].pair != (k < 3 ? 2 : 1) || (k >= 3 && (hits[k].fn > 0.) != loaded))
                    throw std::runtime_error("Unexpected relaxed contact order or load");
            }
        } else {
            const int last_node_hit = cohesive ? 55 : compliant ? 47 :
                                      fixed || kinematic ? 46 : active == 2 ? 44 : 45;
            // The stopped corner leaves the envelope first. In the other linked
            // cases it is the last one to leave.
            const int last_tied_hit = resistance ? 53 : set_velocity ? 48 :
                                      point_mass && !live_mass ? 49 : 47;
            const int last_full = retain ? 43 : 41;
            const bool lifted = set_position && step >= 9 && step < 13;
            const int remaining = lifted ? 2 : pin ? (step <= last_full ? 3 : step <= 44 ? 2 : 0) :
                                  step <= last_node_hit ? 3 : (linked && step <= last_tied_hit ? 1 : 0);
            if (hits.size() != 3 * (active - 1) + remaining)
                throw std::runtime_error("Unexpected contact timing");
        }
        std::array<ChVector3d, n> loads{};
        std::array<ChVector3d, 3> force{}, torque{}, incoming{};
        auto accumulate = [&](int j, const ChVector3d& point, const ChVector3d& load) {
            force[j] += load;
            torque[j] += Vcross(point - supports[j]->GetPos(), load);
            incoming[j] += Vcross(point - center[j], load);
        };
        auto distribute = [&](int patch, const ChVector3d& point, const ChVector3d& load) {
            const auto& tri = ids[patch];
            double u, v;
            bool inside;
            ChVector3d projected;
            utils::PointTrianglePlaneDistance(point, position[tri[0]], position[tri[1]], position[tri[2]],
                                              u, v, inside, projected);
            loads[tri[0]] += (1. - u - v) * load;
            loads[tri[1]] += u * load;
            loads[tri[2]] += v * load;
        };
        for (size_t k = 0; k < hits.size(); ++k) {
            const auto& hit = hits[k];
            if (resistance) {
                if (hit.pair != (k + 3 < hits.size() ? 1 : 2) || (hit.pair == 1 && hit.couple != VNULL))
                    throw std::runtime_error("Unexpected resistance contact order");
                if (step <= 32 && (hit.fn <= 0. || (hit.pair == 2 && hit.couple == VNULL)))
                    throw std::runtime_error("Missing loaded resistance contact");
                incoming[1] += hit.couple;
            } else if (patches == 1 && !live && !relax) {
                const int expected_pair = split == Split::Both ? (k < 4 ? 2 : 1) : active - int(k / 3);
                // Four sweeps leave the first corner unloaded in the taller stack.
                const bool initial_slack = active == 3 && step == 1 && k == 0;
                // Friction transfers the initial floor velocity in a short
                // transient, unloading some rigid contacts on steps 2–3 or 2–8.
                const bool transient = kinematic && mu > 0. && hit.pair == 2 && step >= 2 && step <= (rotating ? 3 : 8);
                // Resetting either endpoint's velocity unloads the tied corner.
                const bool slack = k == 3 && ((pin && step >= 9) ||
                                               (set_velocity && (step == 9 || step == 10 || step >= 25)));
                // The lifted corner reenters unloaded. The tied corner briefly loses load.
                const bool reentry = set_position && ((k == 4 && step == 13) ||
                    (k == 3 && (step == 15 || (step == 14 && mu == 0.))));
                if (hit.pair != expected_pair || (compliant && hit.pair == 2 && hit.fn <= 0.) ||
                    (!transient && step <= 32 && (hit.fn > 0.) == (initial_slack || slack || reentry)) ||
                    (cohesive && step > 32 && step <= 48 && hit.fn >= 0.) ||
                    (hit.pair == 1 && step > (cohesive ? 48 : 32) && hit.fn != 0.))
                    throw std::runtime_error("Unexpected pair order or loading");
            }
            if (margins && hit.pair == 1 && (hit.gap > rigid_envelope[0] + node_envelope[0]) != (step >= 44))
                throw std::runtime_error("Unexpected retained XYZ gap");
            if (split == Split::Lower && hit.pair == 2) {
                // Bullet visits child 1 first, giving upper corners 1, 2, 0.
                const auto local = rotation[1].RotateBack(hit.high - center[1]);
                const int corner = local.x() > 0. ? 1 : local.y() > 0. ? 2 : 0;
                // Rolling contacts follow the remaining XYZ hits.
                const size_t first_rigid = resistance ? hits.size() - 3 : 0;
                if (corner != (k - first_rigid + 1) % 3)
                    throw std::runtime_error("Unexpected compound corner order");
            }
            if (split == Split::Both) {
                constexpr int corners[] = {2, 1, 3, 0, 0, 2, 1};
                const auto p = hit.pair == 2 ? rotation[1].RotateBack(hit.high - center[1]) : hit.high;
                const double mid = hit.pair == 2 ? 0. : .125;
                const int corner = (p.x() > mid ? 1 : 0) + (p.y() > mid ? 2 : 0);
                if (corner != corners[k])
                    throw std::runtime_error("Unexpected two-quad corner order");
            }
            if (self && hit.pair == 3) {
                distribute(0, hit.low, -hit.force);
                distribute(1, hit.high, hit.force);
            } else {
                const int j = count - hit.pair;
                accumulate(j, hit.low, -hit.force);
                if (hit.pair > 1)
                    accumulate(j + 1, hit.high, hit.force);
                else
                    distribute(hit.patch, hit.high, hit.force);
            }
            tangential |= hit.ft > 1e-8;
            const bool low = hit.pair == 3 || (hit.pair == 1 && hit.patch == 0);
            const double limit = materials && low ? .05f : float(mu);
            if (materials && hit.pair == 1 && hit.fn > 1e-6 && std::abs(hit.ft - limit * hit.fn) < 1e-12)
                saturated[hit.patch] = true;
            if (materials && hit.pair == 1 && hit.patch == 1 && hit.ft > .05f * hit.fn + 1e-8)
                above_low_limit = true;
            const double shifted = hit.fn + cohesion / dt;
            if (!(shifted >= -1e-12 && hit.ft <= limit * shifted + 1e-12))
                throw std::runtime_error("Invalid contact cone");
        }
        if (linked) {
            const auto reaction = link->GetReactionOnNode1();
            loads[0] += reaction;
            if (pinned) {
                if (extra->GetPos() != extra_position || extra->GetPosDt() != extra_velocity ||
                    (extra_velocity != VNULL) != retain)
                    throw std::runtime_error("Pinned point mass moved");
            } else if (!((extra_mass * (extra->GetPosDt() - extra_velocity) + dt * (reaction - extra_load)).Length() < 1e-11))
                throw std::runtime_error("Unexpected extra node impulse");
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
            if (patches == 2)
                std::cout << ',' << hit.patch;
            std::cout << ',' << hit.force.x() << ',' << hit.force.y() << ',' << hit.force.z() << ',' << hit.gap;
            for (const auto& v : {hit.normal, hit.low, hit.high})
                std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
            if (resistance)
                std::cout << ',' << hit.couple.x() << ',' << hit.couple.y() << ',' << hit.couple.z();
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
            if (fixed && j == 0) {
                if (floor->GetPos() != ChVector3d(0., 0., -3./16.) || floor->GetRot() != QUNIT ||
                    floor->GetPosDt() != VNULL || floor->GetAngVelLocal() != VNULL)
                    throw std::runtime_error("Fixed support moved");
                if (step <= 32 && !(floor_force.z() < 0.))
                    throw std::runtime_error("Missing support reaction");
            } else if (kinematic && j == 0) {
                const auto target = ChVector3d(0., 0., -3./16.) + step * dt * drift;
                const double half_angle = .5 * step * dt * omega.z();
                const ChQuaternion<> expected_rotation(std::cos(half_angle), 0., 0., std::sin(half_angle));
                const double tolerance = rotating ? 1e-13 : 1e-22;
                if (!((floor->GetPos() - target).Length() < 1e-22 &&
                      (floor->GetPosDt() - drift).Length() < 1e-22 &&
                      (floor->GetRot() - expected_rotation).Length() < tolerance &&
                      (floor->GetAngVelLocal() - omega).Length() < tolerance))
                    throw std::runtime_error("Excessive support recoil");
            } else if (resistance) {
                const auto linear = dp - dt * force[j];
                const auto angular = rotation[j].Rotate(dl) - dt * incoming[j];
                // The last angular projection increases the reported normal
                // without reapplying that increment to the body. The floor
                // normal is vertical, so horizontal impulse and the moment
                // about Z (including the direct couple) still balance.
                if (!(std::hypot(linear.x(), linear.y()) < 1e-11 && std::abs(angular.z()) < 1e-11 &&
                      linear.z() < 1e-11 && (step != 1 || linear.z() < -.006)))
                    throw std::runtime_error("Unexpected resistance impulse");
            } else if (!((dp - dt * force[j]).Length() < 1e-11 && (dl - dt * rotation[j].RotateBack(incoming[j])).Length() < 1e-11))
                throw std::runtime_error("Unexpected floor impulse");
            const auto p = floor->GetPos();
            const auto q = floor->GetRot();
            std::cout << ',' << p.x() << ',' << p.y() << ',' << p.z()
                      << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
            for (const auto& v : {floor->GetPosDt(), floor->GetAngVelLocal()})
                std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
        }
        if (linked)
            for (const auto& v : {extra->GetPos(), extra->GetPosDt(), link->GetReactionOnNode1()})
                std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
        std::cout << '\n';
    }
    // With unequal sweeps patch 1 exceeds the patch 0 friction limit
    // without reaching its own Coulomb bound.
    if (materials && (!saturated[0] || !above_low_limit || (!face_margins && !saturated[1])))
        throw std::runtime_error("Did not exercise both patch friction laws");
    if (tangential != (mu > 0.))
        throw std::runtime_error("Unexpected friction");
}

int main(int argc, char** argv) {
    const std::string mode = argc == 2 ? argv[1] : "";
    std::cout << std::setprecision(17);
    if (mode == "--seam-margins") {
        run<4>(.35, mode);
        return 0;
    }
    if (mode == "--face-materials" || mode == "--face-margins") {
        run<6>(.35, mode);
        return 0;
    }
    for (double mu : {0., .5}) {
        if (mode == "--seam")
            run<4>(mu, mode);
        else if (mode == "--self" || mode == "--faces" || mode == "--face-live")
            run<6>(mu, mode);
        else
            run<3>(mu, mode);
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/stack.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/stack"
"$out/stack" > "$out/cpp.csv"
"$out/stack" --three > "$out/three.csv"
"$out/stack" --self > "$out/self.csv"
"$out/stack" --compound > "$out/compound.csv"
"$out/stack" --compounds > "$out/compounds.csv"
"$out/stack" --margins > "$out/margins.csv"
"$out/stack" --filtered > "$out/filtered.csv"
# Removing only the excluded body's 19 columns must recover the original trajectory.
# A reference program built for Windows writes CR LF, so compare without the CR.
tr -d '\r' < "$out/filtered.csv" |
    awk -F, 'BEGIN {OFS=","} {for(i=NF-56; i<=NF-19; i++) $i=$(i+19); NF-=19; print}' |
    cmp - <(tr -d '\r' < "$out/cpp.csv")
"$out/stack" --live > "$out/live.csv"
"$out/stack" --faces > "$out/faces.csv"
"$out/stack" --face-live > "$out/face-live.csv"
"$out/stack" --face-materials > "$out/face-materials.csv"
"$out/stack" --face-margins > "$out/face-margins.csv"
"$out/stack" --seam > "$out/seam.csv"
"$out/stack" --seam-margins > "$out/seam-margins.csv"
"$out/stack" --fixed > "$out/fixed.csv"
"$out/stack" --kinematic > "$out/kinematic.csv"
"$out/stack" --rotating > "$out/rotating.csv"
"$out/stack" --compliance > "$out/compliance.csv"
"$out/stack" --cohesion > "$out/cohesion.csv"
"$out/stack" --resistance > "$out/resistance.csv"
"$out/stack" --linked > "$out/linked.csv"
"$out/stack" --resistance-linked > "$out/resistance-linked.csv"
"$out/stack" --point-mass > "$out/point-mass.csv"
"$out/stack" --live-mass > "$out/live-mass.csv"
"$out/stack" --velocity > "$out/velocity.csv"
"$out/stack" --pin > "$out/pin.csv"
"$out/stack" --retain > "$out/retain.csv"
"$out/stack" --position > "$out/position.csv"
"$out/stack" --relax > "$out/relax.csv"
