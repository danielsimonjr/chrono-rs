#!/usr/bin/env bash
# Generate the rigid body/BST trajectory with an FEA-enabled Chrono_core.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
usage() {
    echo "Usage: $0 BUILD OUT [--sphere|--capsule|--horizontal|--box|--cylinder|--cylinder-cap|--cylinder-side|--cylinder-tip]" >&2
    exit 2
}
if (( $# > 3 )); then usage; fi
case ${3:-} in
    ""|--sphere|--capsule|--horizontal|--box|--cylinder|--cylinder-cap|--cylinder-side|--cylinder-tip) ;;
    *) usage ;;
esac
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/rigid.cpp" <<'CPP'
#include <array>
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "chrono/collision/ChCollisionShapeBox.h"
#include "chrono/collision/ChCollisionShapeCapsule.h"
#include "chrono/collision/ChCollisionShapeCylinder.h"
#include "chrono/collision/ChCollisionShapeSphere.h"
#include "chrono/collision/ChCollisionShapeTriangleMesh.h"
#include "chrono/core/ChRotation.h"
#include "chrono/geometry/ChTriangleMeshConnected.h"
#include "chrono/fea/ChContactSurfaceMesh.h"
#include "chrono/fea/ChElementShellBST.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/solver/ChSolverLumped.h"
#include "chrono/timestepper/ChTimestepperExplicit.h"

using namespace chrono;
using namespace chrono::fea;

// Normalize the SMC report to the world force and witness on each rigid body.
struct ContactReport : ChContactContainer::ReportContactCallback {
    ChContactable* shell;
    struct Sample {
        std::shared_ptr<ChBody> body;
        ChVector3d center, speed, omega;
        ChVector3d point, force, normal;
        double gap = 0.;
    };
    std::vector<Sample> samples;
    unsigned int mask = 0;

    bool OnReportContact(const ChVector3d& a, const ChVector3d& b, const ChMatrix33<>& plane,
                         double gap, double, const ChVector3d& local, const ChVector3d&,
                         ChContactable* first, ChContactable* second, int) override {
        for (size_t i = 0; i < samples.size(); ++i) {
            auto& sample = samples[i];
            const bool forward = first == shell && second == sample.body.get();
            const bool reverse = second == shell && first == sample.body.get();
            if (!forward && !reverse)
                continue;
            if (mask & (1u << i))
                throw std::runtime_error("Duplicate contact on the same body");
            mask |= 1u << i;
            sample.point = forward ? b : a;
            sample.normal = forward ? plane.GetAxisX() : -plane.GetAxisX();
            sample.gap = gap;
            const ChVector3d world = plane * local;
            sample.force = forward ? world : -world;
            return true;
        }
        throw std::runtime_error("Unexpected contact pair");
    }
};

int main(int argc, char** argv) {
    if (argc != 3)
        return 1;
    const bool with_sphere = std::string(argv[2]) == "--sphere";
    const bool horizontal = std::string(argv[2]) == "--horizontal";
    const bool capsule = horizontal || std::string(argv[2]) == "--capsule";
    const bool box = std::string(argv[2]) == "--box";
    const bool rim = std::string(argv[2]) == "--cylinder";
    const bool side = std::string(argv[2]) == "--cylinder-side";
    const bool tip = std::string(argv[2]) == "--cylinder-tip";
    const bool cylinder = rim || side || tip || std::string(argv[2]) == "--cylinder-cap";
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
    const ChVector3d positions[] = {{-1, -1, 0}, {1, -1, 0}, {0, 1, 0}};
    std::array<std::shared_ptr<ChNodeFEAxyz>, 3> nodes;
    for (size_t i = 0; i < nodes.size(); ++i) {
        nodes[i] = std::make_shared<ChNodeFEAxyz>(positions[i]);
        nodes[i]->SetMass(0.);
        mesh->AddNode(nodes[i]);
    }
    auto face = std::make_shared<ChElementShellBST>();
    face->SetNodes(nodes[0], nodes[1], nodes[2], nullptr, nullptr, nullptr);
    face->AddLayer(0.1, 0., material);
    mesh->AddElement(face);
    auto skin = std::make_shared<ChContactSurfaceMesh>(contact);
    skin->AddFacesFromBoundary(*mesh, sweep, true);
    mesh->AddContactSurface(skin);
    sys.Add(mesh);

    auto report = std::make_shared<ContactReport>();
    report->shell = skin->GetTrianglesXYZ().at(0).get();
    auto add = [&](const ChVector3d& center, std::shared_ptr<ChCollisionShape> shape) {
        auto body = std::make_shared<ChBody>();
        body->SetMass(1.);
        body->SetInertiaXX(ChVector3d(inertia, inertia, inertia));
        body->SetPos(center);
        if (horizontal)
            body->SetRot(QuatFromAngleX(-CH_PI_2));
        if (box)
            body->SetRot(ChQuaternion<>(2., 1., 1., 0.).GetNormalized());
        if (side)
            body->SetRot(QuatFromAngleY(CH_PI_2));
        if (rim)
            body->SetRot(ChQuaternion<>(2., 0., 1., 0.).GetNormalized());
        body->SetPosDt(velocity);
        if (tip)
            body->SetAngVelParent({0., 1., 0.});
        body->AddCollisionShape(shape);
        if (box || cylinder)
            body->GetCollisionModel()->SetSafeMargin(margin);
        body->EnableCollision(true);
        sys.AddBody(body);
        report->samples.push_back({body});
    };
    if (box) {
        // Local +X,-Y,-Z corner points down. The rounded shape reaches
        // (5/3)*(1/8 - margin) + margin = 13/64 m below its centre.
        add({0., 0., 13. / 64.}, std::make_shared<ChCollisionShapeBox>(contact, ChVector3d(0.25)));
    } else if (cylinder) {
        // With axis (4/5,0,3/5), the rounded lower rim reaches
        // (7/5)*(1/8 - margin) + margin = 11/64 m below the centre.
        // The upright cap and horizontal barrel reach exactly 1/8 m.
        add({0., 0., rim ? 11. / 64. : 0.125}, std::make_shared<ChCollisionShapeCylinder>(contact, 0.125, 0.25));
    } else if (capsule) {
        // Orient the segment along Y or Z with the lowest point at z=0.
        add({0., 0., horizontal ? 0.125 : 0.25}, std::make_shared<ChCollisionShapeCapsule>(contact, 0.125, 0.25));
    } else {
        // Off-centre tip at (-0.375, -0.25, sweep) starts above the plate.
        auto triangle = std::make_shared<ChTriangleMeshConnected>();
        triangle->AddTriangle({0.125, 0.125, -0.25}, {-0.125, 0.125, 0.25}, {0.125, -0.125, 0.25});
        add({-0.5, -0.375, 0.25 + sweep},
            std::make_shared<ChCollisionShapeTriangleMesh>(contact, triangle, false, false, sweep));
        if (with_sphere)
            add({0.375, -0.25, 0.25}, std::make_shared<ChCollisionShapeSphere>(contact, 0.25));
    }

    auto write = [&](const ChVector3d& v) {
        if (!std::isfinite(v.Length()))
            throw std::runtime_error("Non-finite state");
        csv << ',' << v.x() << ',' << v.y() << ',' << v.z();
    };
    bool reached_rim = false;
    for (int step = 0; step < 256; ++step) {
        report->mask = 0;
        for (auto& sample : report->samples) {
            sample.center = sample.body->GetPos();
            sample.speed = sample.body->GetPosDt();
            sample.omega = sample.body->GetAngVelParent();
            sample.point = sample.center;
            sample.force = VNULL;
        }
        const auto rotation = report->samples.front().body->GetRot();
        if (!sys.DoStepDynamics(dt))
            throw std::runtime_error("Step failed");
        sys.GetContactContainer()->ReportAllContacts(report);

        // All rigid bodies have unit mass and isotropic inertia. Each shell
        // node has one third of the 12 kg reference mass.
        ChVector3d momentum = VNULL;
        for (const auto& node : nodes)
            momentum += 4. * node->GetPosDt();
        for (const auto& sample : report->samples) {
            const auto torque = Vcross(sample.point - sample.center, sample.force);
            const auto dv = sample.body->GetPosDt() - sample.speed;
            const auto dw = sample.body->GetAngVelParent() - sample.omega;
            if (box && report->mask) {
                const double h = 0.125 - margin;
                const auto local = rotation.RotateBack(sample.point - sample.center);
                const auto offset = local - ChVector3d(h, -h, -h);
                if (offset.x() <= 0 || offset.y() >= 0 || offset.z() >= 0 ||
                    std::abs(offset.Length() - margin) > 1e-6)
                    throw std::runtime_error("Unexpected rounded box corner");
            }
            if (cylinder && report->mask) {
                const auto local = rotation.RotateBack(sample.point - sample.center);
                const double radial = std::hypot(local.x(), local.y()) - (0.125 - margin);
                const double axial = std::abs(local.z()) - (0.125 - margin);
                // GJK can interpolate between supports. Check the distance
                // outside the core even when the witness moves onto a rim.
                const double distance = std::hypot(std::max(0., radial), std::max(0., axial));
                if (distance <= 0 || distance > margin + 1e-6)
                    throw std::runtime_error("Unexpected cylinder surface witness");
                if (rim && (radial <= 0 || axial <= 0 || local.z() >= 0))
                    throw std::runtime_error("Unexpected cylinder rim witness");
                if (side && (radial <= 0 || (step == 0 && axial > 0)))
                    throw std::runtime_error("Unexpected cylinder side witness");
                if (tip && radial > 0)
                    reached_rim = true;
                if (!side && !rim && ((radial > 0 && (!tip || step == 0)) || axial <= 0 || local.z() >= 0))
                    throw std::runtime_error("Unexpected cylinder cap witness");
            }
            if (step == 0) {
                // Use the reported depth for cylinder contacts. The effective
                // mass is 1/2 kg and the initial slip is below the friction cap.
                ChVector3d expected(-1.125, 0., 4.125);
                if (cylinder) {
                    const auto slip = sample.speed + Vcross(sample.omega, sample.point - sample.center);
                    const double speed = Vdot(slip, sample.normal);
                    const auto tangent = slip - speed * sample.normal;
                    expected = (-128. * sample.gap - speed) * sample.normal - (4096. * dt + 0.5) * tangent;
                }
                if (!report->mask || (sample.force - expected).Length() > 1e-10)
                    throw std::runtime_error("Unexpected initial force");
            }
            if ((dv - sample.force * dt).Length() > 1e-10 ||
                (dw * inertia - torque * dt).Length() > 1e-10)
                throw std::runtime_error("Unexpected contact impulse");
            momentum += sample.body->GetPosDt();
        }
        if ((momentum - velocity * report->samples.size()).Length() > 1e-10)
            throw std::runtime_error("Unexpected momentum change");

        csv << step << ',' << sys.GetNumContacts();
        for (const auto& node : nodes) {
            write(node->GetPos());
            write(node->GetPosDt());
        }
        for (const auto& sample : report->samples) {
            write(sample.body->GetPos());
            write(sample.body->GetPosDt());
            write(sample.body->GetAngVelParent());
            const auto q = sample.body->GetRot();
            csv << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
            write(sample.force);
        }
        // A horizontal capsule can move its witness between the centre
        // and either end. Use the pre-step rigid witness for torque checks.
        if (horizontal || box || cylinder)
            write(report->mask ? report->samples.front().point : VNULL);
        // Geometric contacts can remain after the force is clipped to zero.
        if (with_sphere)
            csv << ',' << report->mask;  // bit 0 rigid mesh, bit 1 sphere
        csv << '\n';
    }
    csv.close();
    if (tip && !reached_rim)
        throw std::runtime_error("Cylinder never tipped onto its rim");
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/rigid.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/rigid"
"$out/rigid" "$out/cpp.csv" "${3:-}"
