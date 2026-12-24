#!/usr/bin/env bash
# Generate two-face BST trajectories with an FEA-enabled Chrono_core.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
# Usage: bash shell-cylinder-pair.sh BUILD OUT [--two|--impact|--box-impact|--mesh-impact|--capsule|--box|--box-tilted|--mesh]
# Copy OUT/cpp.csv to rust/tests/shell-cylinder-pair.csv (default),
# rust/tests/shell-cylinder-two.csv (--two, repeats the body block),
# rust/tests/shell-{cylinder,box,mesh}-impact.csv (--impact, --box-impact, --mesh-impact),
# rust/tests/shell-capsule-seam.csv (--capsule, upright capsule),
# rust/tests/shell-box-{flat,tilted}-seam.csv (--box, --box-tilted), or
# rust/tests/shell-mesh-seam.csv (--mesh, two disconnected triangles).
usage() {
    echo "Usage: $0 BUILD OUT [--two|--impact|--box-impact|--mesh-impact|--capsule|--box|--box-tilted|--mesh]" >&2
    exit 2
}
(( $# <= 3 )) || usage
case ${3:-} in
    ""|--two|--impact|--box-impact|--mesh-impact|--capsule|--box|--box-tilted|--mesh) ;;
    *) usage ;;
esac
# Rows contain step, shell contact count, four node (position, velocity) pairs,
# body position, velocity, world spin, quaternion wxyz, face mask,
# then (force, rigid witness) for each of faces 012 and 023.
# Impact modes append the rigid contact count, then each rigid-only world
# force and torque about the pre-step center (body 0 followed by body 1).
# State is post-step. Contacts are pre-step and zero-filled when absent.
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/pair.cpp" <<'CPP'
#include <array>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "chrono/collision/ChCollisionShapeCylinder.h"
#include "chrono/collision/ChCollisionShapeBox.h"
#include "chrono/collision/ChCollisionShapeCapsule.h"
#include "chrono/collision/ChCollisionShapeTriangleMesh.h"
#include "chrono/geometry/ChTriangleMeshConnected.h"
#include "chrono/core/ChRotation.h"
#include "chrono/fea/ChContactSurfaceMesh.h"
#include "chrono/fea/ChElementShellBST.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/solver/ChSolverLumped.h"
#include "chrono/timestepper/ChTimestepperExplicit.h"

using namespace chrono;
using namespace chrono::fea;

// The two slots always identify faces 012 and 023, regardless of callback
// order. A reported witness is on the rigid body, as is the signed world force.
struct ContactReport : ChContactContainer::ReportContactCallback {
    struct Sample {
        std::shared_ptr<ChBody> body;
        ChVector3d center, speed, omega;
        std::array<ChVector3d, 2> force, point;
        ChVector3d rigid_force, rigid_torque;
        unsigned int mask = 0;
    };
    unsigned int rigid_count = 0;
    std::vector<Sample> samples;
    std::array<ChContactable*, 2> faces{};

    bool OnReportContact(const ChVector3d& a, const ChVector3d& b, const ChMatrix33<>& plane,
                         double gap, double, const ChVector3d& local, const ChVector3d& moment,
                         ChContactable* first, ChContactable* second, int) override {
        if (samples.size() == 2) {
            const bool forward = first == samples[0].body.get() && second == samples[1].body.get();
            const bool reverse = first == samples[1].body.get() && second == samples[0].body.get();
            if (forward || reverse) {
                auto& left = samples[forward ? 0 : 1];
                auto& right = samples[forward ? 1 : 0];
                const ChVector3d f = plane * local;
                const ChVector3d t = plane * moment;
                left.rigid_force -= f;
                right.rigid_force += f;
                left.rigid_torque -= Vcross(a - left.center, f) + t;
                right.rigid_torque += Vcross(b - right.center, f) + t;
                ++rigid_count;
                return true;
            }
        }
        for (auto& sample : samples) {
            const auto body = sample.body.get();
            for (size_t i = 0; i < faces.size(); ++i) {
                const bool forward = first == faces[i] && second == body;
                const bool reverse = second == faces[i] && first == body;
                if (!forward && !reverse)
                    continue;
                if (sample.mask & (1u << i))
                    throw std::runtime_error("Duplicate rigid contact on a shell face");
                sample.mask |= 1u << i;
                sample.point[i] = forward ? b : a;
                const ChVector3d world = plane * local;
                sample.force[i] = forward ? world : -world;
                return true;
            }
        }
        throw std::runtime_error("Unexpected contact pair");
    }
};

int main(int argc, char** argv) {
    if (argc != 3)
        return 1;
    const std::string mode = argv[2];
    const bool tilted = mode == "--box-tilted";
    const bool box = tilted || mode == "--box" || mode == "--box-impact";
    const bool capsule = mode == "--capsule";
    const bool mesh_impact = mode == "--mesh-impact";
    const bool impact = mode == "--impact" || mode == "--box-impact" || mesh_impact;
    const bool two = impact || mode == "--two";
    constexpr double margin = 1. / 128.;
    constexpr double sweep = 1. / 32.;
    std::ofstream csv(argv[1]);
    csv.exceptions(std::ios::badbit | std::ios::failbit);
    csv << std::setprecision(17);
    constexpr double dt = 1. / 1024.;
    constexpr double inertia = 0.025;
    const ChVector3d velocity(0.25, 0., -0.125);

    ChSystemSMC sys;
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    sys.SetNumThreads(1, 1, 1);
    sys.SetGravitationalAcceleration(VNULL);
    sys.UseMaterialProperties(false);
    sys.SetContactForceModel(ChSystemSMC::Hooke);
    sys.SetTangentialDisplacementModel(ChSystemSMC::OneStep);
    sys.SetContactStiff(false);
    sys.SetTimestepper(std::make_shared<ChTimestepperEulerSemiImplicit>(&sys));
    sys.SetSolver(std::make_shared<ChSolverLumped>());

    auto contact = std::make_shared<ChContactMaterialSMC>();
    contact->SetKn(128);
    contact->SetKt(4096);
    contact->SetGn(2);
    contact->SetGt(1);
    contact->SetFriction(0.5f);
    contact->SetRestitution(0.4f);

    auto mesh = std::make_shared<ChMesh>();
    mesh->SetAutomaticGravity(false);
    auto elastic = std::make_shared<ChElasticityKirchhoffIsothropic>(1000., 0.);
    auto material = std::make_shared<ChMaterialShellKirchhoff>(elastic);
    material->SetDensity(60.);
    const ChVector3d positions[] = {{-1, -1, 0}, {1, -1, 0}, {1, 1, 0}, {-1, 1, 0}};
    std::array<std::shared_ptr<ChNodeFEAxyz>, 4> nodes;
    for (size_t i = 0; i < nodes.size(); ++i) {
        nodes[i] = std::make_shared<ChNodeFEAxyz>(positions[i]);
        nodes[i]->SetMass(0.);
        mesh->AddNode(nodes[i]);
    }
    // BST neighbor slots 3,4,5 are opposite local nodes 0,1,2.
    // Supply the node across the diagonal so the shared edge resists bending.
    auto lower = std::make_shared<ChElementShellBST>();
    auto upper = std::make_shared<ChElementShellBST>();
    lower->SetNodes(nodes[0], nodes[1], nodes[2], nullptr, nodes[3], nullptr);
    upper->SetNodes(nodes[0], nodes[2], nodes[3], nullptr, nullptr, nodes[1]);
    for (const auto& face : {lower, upper}) {
        face->AddLayer(0.1, 0., material);
        mesh->AddElement(face);
    }
    auto skin = std::make_shared<ChContactSurfaceMesh>(contact);
    skin->AddFacesFromBoundary(*mesh, sweep, true);
    mesh->AddContactSurface(skin);
    sys.Add(mesh);

    auto report = std::make_shared<ContactReport>();
    for (const auto& face : skin->GetTrianglesXYZ()) {
        for (int i = 0; i < 3; ++i) {
            if (face->GetNode(i) == nodes[1])
                report->faces[0] = face.get();
            if (face->GetNode(i) == nodes[3])
                report->faces[1] = face.get();
        }
    }
    if (!report->faces[0] || !report->faces[1] || report->faces[0] == report->faces[1])
        throw std::runtime_error("Expected two distinct BST contact triangles");

    ChVector3d initial_momentum = VNULL;
    auto add = [&](double side, const ChVector3d& speed) {
        auto body = std::make_shared<ChBody>();
        body->SetMass(1.);
        body->SetInertiaXX(ChVector3d(inertia, inertia, inertia));
        const ChVector3d start(side * (impact ? 17./128. : .25), side * (impact ? 14./128. : .25), .125);
        if (mesh_impact) {
            // Each tip loads a different panel face. The vertical triangles
            // face each other above the panel as the bodies approach.
            auto shape = std::make_shared<ChTriangleMeshConnected>();
            shape->AddTriangle({side*.25, -side*.25, -.25}, {side*.125, -side*.25, .25},
                               {side*.25, -side*.5, .25});
            if (side < 0.)
                shape->AddTriangle({0., -.25, 0.}, {0., .25, 0.}, {0., 0., .375});
            else
                shape->AddTriangle({0., -.0625, .0625}, {0., 0., .1875}, {0., .0625, .0625});
            body->SetPos({side*5./128., 0., 9./32.});
            body->AddCollisionShape(std::make_shared<ChCollisionShapeTriangleMesh>(contact, shape, false, false, sweep));
        } else if (mode == "--mesh") {
            // The two tips straddle the diagonal, one above each panel face.
            auto tips = std::make_shared<ChTriangleMeshConnected>();
            tips->AddTriangle({.25, -.25, -.25}, {0., -.25, .25}, {.25, -.5, .25});
            tips->AddTriangle({-.25, .25, -.25}, {0., .25, .25}, {-.25, .5, .25});
            body->SetPos({0., 0., .25 + sweep});
            body->AddCollisionShape(std::make_shared<ChCollisionShapeTriangleMesh>(contact, tips, false, false, sweep));
        } else if (box) {
            if (tilted) {
                // The core corner lies 5/3 of a core half-edge below the COM.
                // With its rounded margin the support height is exactly 13/64.
                body->SetPos({9./128., 0., 13./64.});
                body->SetRot(ChQuaternion<>(2., 1., 1., 0.).GetNormalized());
            } else {
                body->SetPos(start);
            }
            body->AddCollisionShape(std::make_shared<ChCollisionShapeBox>(contact, ChVector3d(0.25)));
            body->GetCollisionModel()->SetSafeMargin(margin);
        } else if (capsule) {
            body->SetPos({-1./64., 0., 0.25});
            body->AddCollisionShape(std::make_shared<ChCollisionShapeCapsule>(contact, 0.125, 0.25));
        } else {
            body->SetPos(start);
            body->SetRot(QuatFromAngleY(CH_PI_2));
            body->AddCollisionShape(std::make_shared<ChCollisionShapeCylinder>(contact, 0.125, 0.25));
            body->GetCollisionModel()->SetSafeMargin(margin);
        }
        body->SetPosDt(speed);
        body->EnableCollision(true);
        sys.AddBody(body);
        report->samples.push_back({body});
        initial_momentum += speed;
    };
    add(two ? -1. : 0., velocity);
    if (two)
        add(1., {-velocity.x(), 0., velocity.z()});

    auto write = [&](const ChVector3d& v) {
        if (!std::isfinite(v.Length()))
            throw std::runtime_error("Non-finite state");
        csv << ',' << v.x() << ',' << v.y() << ',' << v.z();
    };
    bool bent = false, collided = false;
    for (int step = 0; step < 256; ++step) {
        report->rigid_count = 0;
        for (auto& sample : report->samples) {
            sample.rigid_force = sample.rigid_torque = VNULL;
            sample.mask = 0;
            sample.force.fill(VNULL);
            sample.point.fill(VNULL);
            sample.center = sample.body->GetPos();
            sample.speed = sample.body->GetPosDt();
            sample.omega = sample.body->GetAngVelParent();
        }
        if (!sys.DoStepDynamics(dt))
            throw std::runtime_error("Step failed");
        sys.GetContactContainer()->ReportAllContacts(report);
        ChVector3d momentum = VNULL;
        for (const auto& sample : report->samples) {
            if (step == 0) {
                const unsigned expected = mesh_impact ? (sample.center.x() < 0. ? 2u : 1u) : 3u;
                if (sample.mask != expected)
                    throw std::runtime_error("Unexpected initial shell contact faces");
            }
            ChVector3d torque = sample.rigid_torque;
            for (size_t i = 0; i < 2; ++i)
                torque += Vcross(sample.point[i] - sample.center, sample.force[i]);
            const auto force = sample.force[0] + sample.force[1] + sample.rigid_force;
            const auto dv = sample.body->GetPosDt() - sample.speed;
            const auto dw = sample.body->GetAngVelParent() - sample.omega;
            if ((dv - dt * force).Length() > 1e-10 || (inertia * dw - dt * torque).Length() > 1e-10)
                throw std::runtime_error("Unexpected rigid impulse");
            momentum += sample.body->GetPosDt();
        }
        // Each triangle contributes 4 kg to each of its three nodes.
        for (size_t i = 0; i < nodes.size(); ++i)
            momentum += (i % 2 ? 4. : 8.) * nodes[i]->GetPosDt();
        if ((momentum - initial_momentum).Length() > 1e-10)
            throw std::runtime_error("Unexpected total linear momentum");

        const auto origin = nodes[0]->GetPos();
        const auto normal = Vcross(nodes[1]->GetPos() - origin, nodes[2]->GetPos() - origin);
        if (std::abs(Vdot(normal, nodes[3]->GetPos() - origin)) > 1e-4 * normal.Length())
            bent = true;
        csv << step << ',' << sys.GetNumContacts() - report->rigid_count;
        for (const auto& node : nodes) {
            write(node->GetPos());
            write(node->GetPosDt());
        }
        for (const auto& sample : report->samples) {
            const auto& body = sample.body;
            write(body->GetPos());
            write(body->GetPosDt());
            write(body->GetAngVelParent());
            const auto q = body->GetRot();
            csv << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
            csv << ',' << sample.mask;
            for (size_t i = 0; i < 2; ++i) {
                write(sample.force[i]);
                write(sample.point[i]);
            }
        }
        if (impact) {
            csv << ',' << report->rigid_count;
            for (const auto& sample : report->samples) {
                write(sample.rigid_force);
                write(sample.rigid_torque);
            }
            collided |= report->samples[0].rigid_force.Length() > 0.;
        } else if (report->rigid_count) {
            throw std::runtime_error("Unexpected rigid contact");
        }
        csv << '\n';
    }
    csv.close();
    if (impact && !collided)
        throw std::runtime_error("Expected rigid collision");
    if (!bent)
        throw std::runtime_error("Expected bending across the diagonal");
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/pair.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/pair"
"$out/pair" "$out/cpp.csv" "${3:-}"
