#!/usr/bin/env bash
# Generate the moving sphere/BST trajectory with an FEA-enabled Chrono_core.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
if (( $# > 3 )) || [[ -n ${3:-} && $3 != --seam && $3 != --self && $3 != --group ]]; then
    echo "Usage: $0 BUILD OUT [--seam|--self|--group]" >&2
    exit 2
fi
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/sphere.cpp" <<'CPP'
#include <array>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "chrono/collision/ChCollisionShapeSphere.h"
#include "chrono/fea/ChContactSurfaceMesh.h"
#include "chrono/fea/ChElementShellBST.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/solver/ChSolverLumped.h"
#include "chrono/timestepper/ChTimestepperExplicit.h"

using namespace chrono;
using namespace chrono::fea;

// Slot 0 is the force on the sphere from the base. Slot 1 is the force
// on the sphere from the other face (--seam, --group) or on the tip from
// the base (--self).
// Keep the geometric contact mask even when SMC clips the load to zero.
struct ContactReport : ChContactContainer::ReportContactCallback {
    std::array<ChContactable*, 2> source;
    std::array<ChContactable*, 2> target;
    std::array<ChVector3d, 2> forces;
    unsigned int mask = 0;

    bool OnReportContact(const ChVector3d&, const ChVector3d&, const ChMatrix33<>& plane,
                         double, double, const ChVector3d& local, const ChVector3d&,
                         ChContactable* first, ChContactable* second, int) override {
        for (int i = 0; i < 2; ++i) {
            const bool forward = first == source[i] && second == target[i];
            const bool reverse = second == source[i] && first == target[i];
            if (!forward && !reverse)
                continue;
            if (mask & (1u << i))
                throw std::runtime_error("Duplicate contact on one pair");
            mask |= 1u << i;
            const ChVector3d world = plane * local;
            forces[i] = forward ? world : -world;
            return true;
        }
        throw std::runtime_error("Unexpected contact pair");
    }
};

int main(int argc, char** argv) {
    if (argc != 3)
        return 1;
    const bool seam = std::string(argv[2]) == "--seam";
    const bool mixed = std::string(argv[2]) == "--self";
    const bool group = std::string(argv[2]) == "--group";
    const bool two_faces = seam || mixed || group;
    const double sweep = 1. / 32.;
    std::ofstream csv(argv[1]);
    csv.exceptions(std::ios::badbit | std::ios::failbit);
    csv << std::setprecision(17);
    constexpr double dt = 1. / 1024.;
    constexpr double radius = 0.25;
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
    auto upper = group ? std::make_shared<ChMesh>() : mesh;
    auto elastic = std::make_shared<ChElasticityKirchhoffIsothropic>(1000., 0.);
    auto material = std::make_shared<ChMaterialShellKirchhoff>(elastic);
    material->SetDensity(60.);
    std::vector<ChVector3d> positions = {{-1, -1, 0}, {1, -1, 0}, {0, 1, 0}};
    if (seam) {
        positions[2] = {-1, 1, 0};
        positions.push_back({1, 1, 0});
    } else if (mixed) {
        // The stationary tip bears on the left side, clear of the sliding sphere.
        positions.push_back({-0.375, -0.25, sweep});
        positions.push_back({-0.625, -0.25, sweep + 0.5});
        positions.push_back({-0.375, -0.5, sweep + 0.5});
    } else if (group) {
        // Independent downward-facing panel touching the top of the sphere.
        positions.push_back({-1, -1, 2 * radius});
        positions.push_back({0, 1, 2 * radius});
        positions.push_back({1, -1, 2 * radius});
    }
    std::vector<std::shared_ptr<ChNodeFEAxyz>> nodes(positions.size());
    for (size_t i = 0; i < nodes.size(); ++i) {
        nodes[i] = std::make_shared<ChNodeFEAxyz>(positions[i]);
        nodes[i]->SetMass(0.);
        (i < 3 ? mesh : upper)->AddNode(nodes[i]);
    }
    auto face = std::make_shared<ChElementShellBST>();
    face->SetNodes(nodes[0], nodes[1], nodes[2], seam ? nodes[3] : nullptr, nullptr, nullptr);
    face->AddLayer(0.1, 0., material);
    mesh->AddElement(face);
    if (two_faces) {
        auto other = std::make_shared<ChElementShellBST>();
        if (seam) {
            // Shared edge (1,2) lies opposite nodes 0 and 3 respectively.
            other->SetNodes(nodes[1], nodes[3], nodes[2], nullptr, nodes[0], nullptr);
        } else {
            other->SetNodes(nodes[3], nodes[4], nodes[5], nullptr, nullptr, nullptr);
        }
        other->AddLayer(0.1, 0., material);
        upper->AddElement(other);
    }
    auto attach = [&](const std::shared_ptr<ChMesh>& panel) {
        panel->SetAutomaticGravity(false);
        auto skin = std::make_shared<ChContactSurfaceMesh>(contact);
        skin->AddFacesFromBoundary(*panel, sweep, true);
        panel->AddContactSurface(skin);
        sys.Add(panel);
        return skin;
    };
    auto skin = attach(mesh);
    auto other_skin = group ? attach(upper) : skin;

    auto sphere = std::make_shared<ChBody>();
    sphere->SetMass(1.);
    sphere->SetInertiaXX(ChVector3d(inertia, inertia, inertia));
    sphere->SetPos(ChVector3d(0., 0., radius));
    sphere->SetPosDt(velocity);
    sphere->SetAngVelParent(VNULL);
    sphere->AddCollisionShape(std::make_shared<ChCollisionShapeSphere>(contact, radius));
    sphere->EnableCollision(true);
    sys.AddBody(sphere);

    auto report = std::make_shared<ContactReport>();
    if (two_faces) {
        ChContactable* base = skin->GetTrianglesXYZ().at(0).get();
        ChContactable* other = other_skin->GetTrianglesXYZ().at(group ? 0 : 1).get();
        report->source = {base, mixed ? base : other};
        report->target = {sphere.get(), mixed ? other : sphere.get()};
    }
    auto write = [&](const ChVector3d& v) {
        if (!std::isfinite(v.Length()))
            throw std::runtime_error("Non-finite state");
        csv << ',' << v.x() << ',' << v.y() << ',' << v.z();
    };
    for (int step = 0; step < 256; ++step) {
        if (!sys.DoStepDynamics(dt))
            throw std::runtime_error("Step failed");
        if (step == 0) {
            // Reduced mass 1/2. Tangential load is below the friction cap.
            const double tangent = -0.25 * (4096 * dt + 0.5);
            const ChVector3d lower_force(tangent, 0., 128. * sweep + 0.125);
            const ChVector3d upper_force(tangent, 0., -128. * sweep + 0.125);
            const ChVector3d force = lower_force + (group ? upper_force : (seam ? lower_force : VNULL));
            // In the group the two tangential loads exert opposite moments.
            const ChVector3d torque(0., group ? 0. : -radius * force.x(), 0.);
            if (sys.GetNumContacts() != (two_faces ? 2u : 1u) ||
                ((sphere->GetPosDt() - velocity) / dt - force).Length() > 1e-10 ||
                (sphere->GetAngVelParent() * (inertia / dt) - torque).Length() > 1e-10)
                throw std::runtime_error("Unexpected first contact impulse");
        }
        csv << step << ',' << sys.GetNumContacts();
        for (const auto& node : nodes) {
            write(node->GetPos());
            write(node->GetPosDt());
        }
        write(sphere->GetPos());
        write(sphere->GetPosDt());
        write(sphere->GetAngVelParent());
        if (two_faces) {
            report->mask = 0;
            report->forces.fill(VNULL);
            sys.GetContactContainer()->ReportAllContacts(report);
            for (const auto& force : report->forces)
                write(force);
            csv << ',' << report->mask;
        }
        csv << '\n';
    }
    csv.close();
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/sphere.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/sphere"
"$out/sphere" "$out/cpp.csv" "${3:-}"
