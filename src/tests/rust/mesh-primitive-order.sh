#!/usr/bin/env bash
# Probe Bullet compound child traversal, manifold creation and Chrono contact
# reporting on a four-face floor. Requires a Linux shared Chrono_core with
# single-precision Bullet, built as described in mesh-box.sh.
#   bash src/tests/rust/mesh-primitive-order.sh BUILD OUT
# OUT/order.csv groups observations by primitive, fan offset and insertion
# order. offset=1 moves only the shared vertex from (1/2,1/2) to (17/32,1/2).
# reverse=1 adds the primitive first. meshFirst=1 indicates that the mesh is
# body A in the Bullet manifold. Each ordinal has the triangle IDs (zero-based
# mesh indices) seen at each stage.
# Witnesses and normals in the same row follow the Chrono report order.
set -euo pipefail
build=$(realpath "${1:?Provide a configured Chrono_core build directory}")
mkdir -p "${2:?Provide a scratch output directory}"
out=$(realpath "$2")
cache=$build/CMakeCache.txt
if [[ ! -r "$build/lib/libChrono_core.so" || ! -r "$cache" ]]; then
    echo "Expected a shared Chrono_core build with CMakeCache.txt under $build" >&2
    exit 1
fi
setting() { sed -n "s/^$1:[^=]*=//p" "$cache"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
if [[ ! -r "$eigen/Eigen/Core" ]]; then
    for inc in /usr/include/eigen3 /usr/local/include/eigen3; do
        if [[ -r "$inc/Eigen/Core" ]]; then eigen=$inc; break; fi
    done
fi
if [[ ! -r "$eigen/Eigen/Core" ]]; then
    echo "Set EIGEN3_INCLUDE_DIR to the Eigen include directory used by Chrono_core" >&2
    exit 1
fi

cat > "$out/mesh-primitive-order.cpp" <<'CPP'
#include "chrono/collision/ChCollisionShapeBox.h"
#include "chrono/collision/ChCollisionShapeCylinder.h"
#include "chrono/collision/ChCollisionShapeTriangleMesh.h"
#include "chrono/geometry/ChTriangleMeshConnected.h"
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChContactContainer.h"
#include "chrono/physics/ChContactMaterialNSC.h"
#include "chrono/physics/ChSystemNSC.h"
#include "BulletCollision/CollisionDispatch/cbtCompoundCollisionAlgorithm.h"
#include "BulletCollision/CollisionDispatch/cbtCollisionObject.h"
#include "BulletCollision/CollisionShapes/cbtCompoundShape.h"
#include <array>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <utility>
#include <vector>

using namespace chrono;
using V = ChVector3d;
static_assert(sizeof(cbtScalar) == 4, "This test requires single-precision Bullet");

static std::vector<const cbtCollisionShape*> visited;
static std::vector<const cbtPersistentManifold*> started;

bool Visit(const cbtCollisionShape*, const cbtCollisionShape* child) {
    visited.push_back(child);
    return true;
}

void Start(cbtPersistentManifold* const& manifold) {
    started.push_back(manifold);
}

struct Hit {
    V mesh, primitive, normal;
    double gap;
};

struct Report : ChContactContainer::ReportContactCallback {
    ChBody* floor;
    std::vector<Hit> hits;
    explicit Report(ChBody* floor) : floor(floor) {}

    bool OnReportContact(const V& a, const V& b, const ChMatrix33<>& plane, double gap, double,
                         const V&, const V&, ChContactable* A, ChContactable* B, int) override {
        if (A == floor)
            hits.push_back({a, b, plane.GetAxisX(), gap});
        else if (B == floor)
            hits.push_back({b, a, -plane.GetAxisX(), gap});
        else
            throw std::runtime_error("Unexpected contact body");
        return true;
    }
};

void xyz(const V& p) {
    std::cout << ',' << p.x() << ',' << p.y() << ',' << p.z();
}

void run(bool cylinder, bool reverse, bool offset) {
    ChSystemNSC sys;
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    sys.SetGravitationalAcceleration(VNULL);
    sys.SetMaxPenetrationRecoverySpeed(8.);
    sys.SetSolverType(ChSolver::Type::BARZILAIBORWEIN);
    auto solver = sys.GetSolver()->AsIterative();
    solver->EnableDiagonalPreconditioner(false);
    solver->SetMaxIterations(300);
    solver->SetTolerance(1e-11);
    auto material = std::make_shared<ChContactMaterialNSC>();
    material->SetFriction(0);
    material->SetRestitution(0);

    auto mesh = std::make_shared<ChTriangleMeshConnected>();
    mesh->GetCoordsVertices() = {{0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {1, 1, 0}, {offset ? 17. / 32. : 0.5, 0.5, 0}};
    mesh->GetIndicesVertices() = {{0, 1, 4}, {1, 3, 4}, {3, 2, 4}, {2, 0, 4}};
    auto floor = std::make_shared<ChBody>();
    floor->SetFixed(true);
    floor->AddCollisionShape(std::make_shared<ChCollisionShapeTriangleMesh>(material, mesh, true, false, 1. / 32.));
    floor->GetCollisionModel()->SetEnvelope(0);
    floor->EnableCollision(true);

    auto body = std::make_shared<ChBody>();
    body->SetMass(2.);
    body->SetInertiaXX({1, 1, 1});
    if (cylinder)
        body->AddCollisionShape(std::make_shared<ChCollisionShapeCylinder>(material, 0.1875, 0.5));
    else
        body->AddCollisionShape(std::make_shared<ChCollisionShapeBox>(material, V(0.5, 0.25, 0.375)));
    body->GetCollisionModel()->SetSafeMargin(0);
    body->GetCollisionModel()->SetEnvelope(0);
    body->SetPos({0.5, 0.5, (cylinder ? 0.25 : 0.1875) + 1. / 32. - 1. / 512.});
    body->EnableCollision(true);
    sys.AddBody(reverse ? body : floor);
    sys.AddBody(reverse ? floor : body);

    visited.clear();
    started.clear();
    if (gCompoundChildShapePairCallback || gContactStartedCallback)
        throw std::runtime_error("Expected unused global Bullet callbacks");
    gCompoundChildShapePairCallback = Visit;
    gContactStartedCallback = Start;
    const bool ok = sys.DoStepDynamics(1. / 256.);
    gCompoundChildShapePairCallback = nullptr;
    gContactStartedCallback = nullptr;
    auto report = std::make_shared<Report>(floor.get());
    sys.GetContactContainer()->ReportAllContacts(report);
    if (!ok || visited.size() != 4 || started.size() != 4 || report->hits.size() != 4)
        throw std::runtime_error("Expected four visits, manifolds and reported contacts");
    for (const auto* manifold : started)
        if (manifold->getNumContacts() != 1)
            throw std::runtime_error("Expected a single contact per triangle");

    // Identify the compound independently of body insertion order. Recover
    // visitation from child pointers and creation from Bullet's face indices.
    const auto* a = started[0]->getBody0()->getCollisionShape();
    const auto* b = started[0]->getBody1()->getCollisionShape();
    if (a->isCompound() == b->isCompound())
        throw std::runtime_error("Expected a single compound mesh");
    const bool mesh_first = a->isCompound();
    const auto* compound = static_cast<const cbtCompoundShape*>(mesh_first ? a : b);
    if (compound->getNumChildShapes() != 4)
        throw std::runtime_error("Unexpected child count");
    auto face = [&](const cbtManifoldPoint& pt) { return mesh_first ? pt.m_index0 : pt.m_index1; };
    const auto expected = offset ? std::array<int, 4>{1, 3, 2, 0} : std::array<int, 4>{3, 2, 1, 0};
    for (int i = 0; i < 4; ++i) {
        int visit = 0;
        while (visit < 4 && compound->getChildShape(visit) != visited[i])
            ++visit;
        if (visit == 4)
            throw std::runtime_error("Unknown compound child");
        int creation = face(started[i]->getContactPoint(0));
        const auto& hit = report->hits[i];
        int reported = -1;
        // Both envelopes are zero. The refreshed world witnesses are passed
        // directly to Chrono and allow an independent lookup of the face.
        for (const auto* manifold : started) {
            const auto& pt = manifold->getContactPoint(0);
            auto pa = pt.getPositionWorldOnA();
            auto pb = pt.getPositionWorldOnB();
            if (!mesh_first)
                std::swap(pa, pb);
            if (hit.mesh == V(pa.x(), pa.y(), pa.z()) && hit.primitive == V(pb.x(), pb.y(), pb.z())) {
                if (reported != -1)
                    throw std::runtime_error("Ambiguous witnesses");
                reported = face(pt);
            }
        }
        if (reported == -1 || !(hit.gap < 0))
            throw std::runtime_error("Unmatched or nonpenetrating contact");
        if (visit != expected[i] || creation != expected[i] || reported != expected[i])
            throw std::runtime_error("Unexpected triangle visitation, creation or report order");
        std::cout << (cylinder ? "cylinder" : "box") << ',' << offset << ',' << reverse << ',' << i << ','
                  << visit << ',' << creation << ',' << reported << ',' << mesh_first << ',' << hit.gap;
        xyz(hit.mesh);
        xyz(hit.primitive);
        xyz(hit.normal);
        std::cout << '\n';
    }
}

int main() {
    std::cout << std::setprecision(17)
              << "primitive,offset,reverse,ordinal,visited,started,reported,meshFirst,gap,"
              << "meshX,meshY,meshZ,primitiveX,primitiveY,primitiveZ,nx,ny,nz\n";
    for (bool cylinder : {false, true})
        for (bool offset : {false, true})
            for (bool reverse : {false, true})
                run(cylinder, reverse, offset);
}
CPP

"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -I"$root/src/chrono/collision/bullet" -isystem "$eigen" \
    "$out/mesh-primitive-order.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/mesh-primitive-order"
"$out/mesh-primitive-order" > "$out/order.csv"
