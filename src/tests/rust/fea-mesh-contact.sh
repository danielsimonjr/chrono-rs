#!/usr/bin/env bash
# Usage: bash fea-mesh-contact.sh BUILD OUT [--mesh | --free] (FEA-enabled shared Chrono_core)
# An ANCF shell falling on a fixed box in a ChSystemSMC with Bullet collision, ChTimestepperEulerImplicitLinearized
# and ChSolverSparseLU, gravity (0, 0, -9.81), 100 steps of 1 ms. The collision envelope is 0.002 m and the safe
# margin 0.001 m (ChCollisionModel::SetDefaultSuggestedEnvelope and SetDefaultSuggestedMargin, set before any shape),
# the SMC settings are the defaults of ChSystemSMC (Hertz, OneStep, material properties, slip threshold 1e-4).
#   mesh   one ChMesh of 2 x 2 ChElementShellANCF_3423 (0.1 x 0.1 each, one layer 0.01 of ChMaterialShellANCF density
#          500, E 2e6, nu 0.3, alpha damping 0.01) on nine ChNodeFEAxyzD nodes, node (i, j) at
#          R (0.1 i - 0.1, 0.1 j - 0.1, 0) + (0, 0, 0.012) with the slope R (0, 0, 1), R the rotation of 0.05 rad
#          about Y, every node with the velocity (0.1, 0, -0.2);
#   box    a fixed ChBody of mass 10 at (0, 0, -0.05) with a box shape of 1 x 1 x 0.1;
#   materials  ChContactMaterialSMC with E 2e5, nu 0.3, restitution 0.8, friction 0.3 on the box and on the surface.
# The contact surface is a ChContactSurfaceNodeCloud with a point radius 0.005 on the nine nodes; with --mesh it is a
# ChContactSurfaceMesh from AddFacesFromBoundary with a sphere-swept radius 0.005 instead, and the table is
# OUT/fea-mesh-contact-faces.csv instead of OUT/fea-mesh-contact.csv. With --free the box is a free body with the
# inertia (0.8417, 0.8417, 1.6667), the velocity (0, 0, 0.3) and the local angular velocity (0.4, -0.3, 0.2), and the
# table is OUT/fea-mesh-contact-free.csv; each record 2 then ends with the position, quaternion, velocity and local
# angular velocity of the box.
# The table, headerless, 17 significant digits:
#   1, node, position and slope, velocity and slope rate (the initial state of nodes 0-8);
#   2, step, time, contacts, then the position, slope, velocity and slope rate of the nodes 0-8, then the force and
#      the torque of the box (ChBody::GetContactForce, GetContactTorque) after the step;
#   3, step, node or face, pA (surface side), pB (box side), the normal from the surface to the box, the distance,
#      the effective radius and the force on the box in world axes, for each
#      contact of the step in the order of ChContactContainerSMC::ReportAllContacts. The node is the index of the
#      mesh node of a ChContactNodeXYZ; the face is the index of the triangle in the surface.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
faces=0
free=0
table=fea-mesh-contact
if [ "${3:-}" = "--mesh" ]; then
    faces=1
    table=fea-mesh-contact-faces
elif [ "${3:-}" = "--free" ]; then
    free=1
    table=fea-mesh-contact-free
fi
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/contact.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <string>
#include <vector>

#include "chrono/collision/ChCollisionModel.h"
#include "chrono/collision/ChCollisionShapeBox.h"
#include "chrono/fea/ChContactSurfaceMesh.h"
#include "chrono/fea/ChContactSurfaceNodeCloud.h"
#include "chrono/fea/ChElementShellANCF_3423.h"
#include "chrono/fea/ChMaterialShellANCF.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChContactContainerSMC.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono/timestepper/ChTimestepper.h"

using namespace chrono;
using namespace chrono::fea;

static std::vector<std::shared_ptr<ChNodeFEAxyzD>> nodes;
static std::shared_ptr<ChContactSurfaceMesh> surface_mesh;

static void put(std::ostream& out, const ChVector3d& v) { out << "," << v.x() << "," << v.y() << "," << v.z(); }

class Report : public ChContactContainer::ReportContactCallback {
  public:
    int step = 0;
    bool OnReportContact(const ChVector3d& pA, const ChVector3d& pB, const ChMatrix33<>& plane, double distance,
                         double eff_radius, const ChVector3d& force, const ChVector3d& torque, ChContactable* a,
                         ChContactable* b, int offset) override {
        bool surface_first = dynamic_cast<ChBody*>(a) == nullptr;
        ChContactable* surface = surface_first ? a : b;
        int id = -1;
        if (auto node = dynamic_cast<ChContactNodeXYZ*>(surface)) {
            for (size_t i = 0; i < nodes.size(); i++)
                if (nodes[i].get() == node->GetNode())
                    id = (int)i;
        } else if (auto face = dynamic_cast<ChContactTriangleXYZ*>(surface)) {
            const auto& list = surface_mesh->GetTrianglesXYZ();
            for (size_t i = 0; i < list.size(); i++)
                if (list[i].get() == face)
                    id = (int)i;
        }
        // Report the surface side first, the normal from the surface to the box and the force on the box.
        double sign = surface_first ? 1. : -1.;
        std::cout << "3," << step << "," << id;
        put(std::cout, surface_first ? pA : pB);
        put(std::cout, surface_first ? pB : pA);
        put(std::cout, plane.GetAxisX() * sign);
        std::cout << "," << distance << "," << eff_radius;
        // The force is on B in the contact frame of the pair.
        ChVector3d on_b = plane * force;
        put(std::cout, surface_first ? on_b : -on_b);
        std::cout << "\n";
        return true;
    }
};

int main(int argc, char** argv) {
    int faces = std::stoi(argv[1]);
    int free_box = std::stoi(argv[2]);
    std::cout << std::setprecision(17);
    ChCollisionModel::SetDefaultSuggestedEnvelope(0.002);
    ChCollisionModel::SetDefaultSuggestedMargin(0.001);
    ChSystemSMC sys;
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    sys.SetGravitationalAcceleration(ChVector3d(0, 0, -9.81));

    auto material = chrono_types::make_shared<ChContactMaterialSMC>();
    material->SetYoungModulus(2e5f);
    material->SetPoissonRatio(0.3f);
    material->SetRestitution(0.8f);
    material->SetFriction(0.3f);

    auto box = chrono_types::make_shared<ChBody>();
    box->SetMass(10);
    box->SetPos(ChVector3d(0, 0, -0.05));
    box->SetFixed(!free_box);
    if (free_box) {
        box->SetInertiaXX(ChVector3d(0.8417, 0.8417, 1.6667));
        box->SetPosDt(ChVector3d(0, 0, 0.3));
        box->SetAngVelLocal(ChVector3d(0.4, -0.3, 0.2));
    }
    box->AddCollisionShape(chrono_types::make_shared<ChCollisionShapeBox>(material, 1., 1., 0.1));
    box->EnableCollision(true);
    sys.AddBody(box);

    auto mesh = chrono_types::make_shared<ChMesh>();
    ChQuaternion<> tilt = QuatFromAngleY(0.05);
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            ChVector3d p = tilt.Rotate(ChVector3d(0.1 * i - 0.1, 0.1 * j - 0.1, 0)) + ChVector3d(0, 0, 0.012);
            auto node = chrono_types::make_shared<ChNodeFEAxyzD>(p, tilt.Rotate(ChVector3d(0, 0, 1)));
            node->SetPosDt(ChVector3d(0.1, 0, -0.2));
            mesh->AddNode(node);
            nodes.push_back(node);
        }
    }
    auto shell = chrono_types::make_shared<ChMaterialShellANCF>(500, 2e6, 0.3);
    for (int i = 0; i < 2; i++) {
        for (int j = 0; j < 2; j++) {
            auto element = chrono_types::make_shared<ChElementShellANCF_3423>();
            element->SetNodes(nodes[3 * i + j], nodes[3 * (i + 1) + j], nodes[3 * (i + 1) + j + 1], nodes[3 * i + j + 1]);
            element->SetDimensions(0.1, 0.1);
            element->AddLayer(0.01, 0, shell);
            element->SetAlphaDamp(0.01);
            mesh->AddElement(element);
        }
    }
    if (faces) {
        surface_mesh = chrono_types::make_shared<ChContactSurfaceMesh>(material);
        mesh->AddContactSurface(surface_mesh);
        surface_mesh->AddFacesFromBoundary(*mesh, 0.005);
    } else {
        auto cloud = chrono_types::make_shared<ChContactSurfaceNodeCloud>(material);
        mesh->AddContactSurface(cloud);
        for (auto& node : nodes)
            cloud->AddNode(node, 0.005);
    }
    sys.Add(mesh);

    auto solver = chrono_types::make_shared<ChSolverSparseLU>();
    sys.SetSolver(solver);
    sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);

    auto state = [&](std::ostream& out, const std::shared_ptr<ChNodeFEAxyzD>& n) {
        put(out, n->GetPos());
        put(out, n->GetSlope1());
        put(out, n->GetPosDt());
        put(out, n->GetSlope1Dt());
    };
    for (size_t i = 0; i < nodes.size(); i++) {
        std::cout << "1," << i;
        state(std::cout, nodes[i]);
        std::cout << "\n";
    }
    if (faces) {
        // The triangles of the surface as node triples (record 4).
        for (const auto& face : surface_mesh->GetTrianglesXYZ()) {
            std::cout << "4";
            for (int k = 0; k < 3; k++)
                for (size_t i = 0; i < nodes.size(); i++)
                    if (nodes[i] == face->GetNode(k))
                        std::cout << "," << i;
            std::cout << "\n";
        }
    }
    auto report = chrono_types::make_shared<Report>();
    for (int step = 1; step <= 100; step++) {
        sys.DoStepDynamics(1e-3);
        report->step = step;
        sys.GetContactContainer()->ReportAllContacts(report);
        std::cout << "2," << step << "," << sys.GetChTime() << "," << sys.GetNumContacts();
        for (auto& node : nodes)
            state(std::cout, node);
        put(std::cout, box->GetContactForce());
        put(std::cout, box->GetContactTorque());
        if (free_box) {
            put(std::cout, box->GetPos());
            const ChQuaternion<>& q = box->GetRot();
            std::cout << "," << q.e0() << "," << q.e1() << "," << q.e2() << "," << q.e3();
            put(std::cout, box->GetPosDt());
            put(std::cout, box->GetAngVelLocal());
        }
        std::cout << "\n";
    }
    return 0;
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/contact.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/contact"
"$out/contact" "$faces" "$free" > "$out/$table.csv"
