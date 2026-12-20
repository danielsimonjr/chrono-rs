#!/usr/bin/env bash
# Exercise the shared dispatcher slots of a box and a cylinder on one mesh.
# Same single-precision Bullet build as mesh-primitive-repeat.sh.
#   bash src/tests/rust/mesh-mixed-repeat.sh BUILD OUT
#   cmp OUT/mixed.csv rust/tests/mesh-mixed-repeat.csv
# order gives body insertion order (m=mesh, b=box, c=cylinder). The fixed
# mesh has family 0, mask 0x7fff. Both movers use family 1, mask 0x7ffd,
# so they interact only with the floor. No time integration or full lifts.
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

cat > "$out/mesh-mixed-repeat.cpp" <<'CPP'
#include "chrono/collision/ChCollisionShapeBox.h"
#include "chrono/collision/ChCollisionShapeCylinder.h"
#include "chrono/collision/ChCollisionShapeTriangleMesh.h"
#include "chrono/geometry/ChTriangleMeshConnected.h"
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChContactContainer.h"
#include "chrono/physics/ChContactMaterialNSC.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/collision/bullet/ChCollisionSystemBullet.h"
#include <array>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

using namespace chrono;
using V = ChVector3d;
static_assert(sizeof(cbtScalar) == 4, "This test requires single-precision Bullet");

struct Hit {
    ChContactable* body;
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
            hits.push_back({B, a, b, plane.GetAxisX(), gap});
        else if (B == floor)
            hits.push_back({A, b, a, -plane.GetAxisX(), gap});
        else
            throw std::runtime_error("Unexpected contact between movers");
        return true;
    }
};

void xyz(const V& p) {
    std::cout << ',' << p.x() << ',' << p.y() << ',' << p.z();
}

// Match each Chrono report to a Bullet contact in global dispatcher order.
// The envelopes are zero, so the reported witnesses are unchanged.
std::vector<int> Identify(const ChSystemNSC& sys, const Report& report, ChBody* box, ChBody* cylinder) {
    const auto bullet = std::static_pointer_cast<ChCollisionSystemBullet>(sys.GetCollisionSystem());
    auto dispatcher = bullet->GetBulletCollisionWorld()->getDispatcher();
    std::vector<int> children;
    for (int slot = 0; slot < dispatcher->getNumManifolds(); ++slot) {
        const auto* manifold = dispatcher->getManifoldByIndexInternal(slot);
        if (!manifold->getBody0()->getCollisionShape()->isCompound())
            throw std::runtime_error("Expected the mesh as body A");
        auto shape = manifold->getBody1()->getCollisionShape()->getShapeType();
        if (shape != BOX_SHAPE_PROXYTYPE && shape != CYLINDER_SHAPE_PROXYTYPE)
            throw std::runtime_error("Unexpected primitive");
        for (int j = 0; j < manifold->getNumContacts(); ++j) {
            const auto& pt = manifold->getContactPoint(j);
            const auto& a = pt.getPositionWorldOnA();
            const auto& b = pt.getPositionWorldOnB();
            const auto& n = pt.m_normalWorldOnB;
            V normal(-n.x(), -n.y(), -n.z());
            normal.Normalize();
            ChMatrix33<> plane;
            plane.SetFromAxisX(normal, VECT_Y);
            const auto& hit = report.hits.at(children.size());
            if (hit.body != (shape == BOX_SHAPE_PROXYTYPE ? box : cylinder) ||
                hit.mesh != V(a.x(), a.y(), a.z()) || hit.primitive != V(b.x(), b.y(), b.z()) ||
                hit.gap != pt.getDistance() || hit.normal != plane.GetAxisX())
                throw std::runtime_error("Reported contact differs from Bullet manifold");
            if (pt.m_index0 < 0 || pt.m_index0 >= 4)
                throw std::runtime_error("Invalid triangle ID");
            children.push_back(pt.m_index0);
        }
    }
    return children;
}

// Match mesh_contact_mode.mjs. Bind the second mover after Bullet has
// created both child manifolds for the first mover.
void CheckAppend(bool cylinder) {
    ChSystemNSC sys;
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    auto material = std::make_shared<ChContactMaterialNSC>();
    auto mesh = std::make_shared<ChTriangleMeshConnected>();
    mesh->GetCoordsVertices() = {{-2, -2, 0}, {2, -2, 0}, {2, 2, 0}, {-2, 2, 0}};
    mesh->GetIndicesVertices() = {{0, 1, 2}, {0, 2, 3}};
    auto floor = std::make_shared<ChBody>();
    floor->SetFixed(true);
    floor->AddCollisionShape(std::make_shared<ChCollisionShapeTriangleMesh>(material, mesh, true, false, 1. / 32.));
    floor->GetCollisionModel()->SetEnvelope(0);
    floor->EnableCollision(true);
    sys.AddBody(floor);

    std::array<std::shared_ptr<ChBody>, 2> movers;
    for (size_t i = 0; i < movers.size(); ++i) {
        auto& body = movers[i];
        body = std::make_shared<ChBody>();
        if (cylinder)
            body->AddCollisionShape(std::make_shared<ChCollisionShapeCylinder>(material, 0.1875, 0.5));
        else
            body->AddCollisionShape(std::make_shared<ChCollisionShapeBox>(material, V(0.5, 0.25, 0.5)));
        body->GetCollisionModel()->SetSafeMargin(1. / 128.);
        body->GetCollisionModel()->SetEnvelope(0);
        body->EnableCollision(true);
        body->SetPos(V(i, i, 0.25 + 1. / 32. - 1. / 512.));
        sys.AddBody(body);
        if (i > 0)
            sys.GetCollisionSystem()->BindItem(body);
        sys.ComputeCollisions();
        auto report = std::make_shared<Report>(floor.get());
        sys.GetContactContainer()->ReportAllContacts(report);
        if (report->hits.size() != 2 * (i + 1))
            throw std::runtime_error("Expected two floor contacts per mover");
        for (size_t j = 0; j < report->hits.size(); ++j)
            if (report->hits[j].body != movers[j / 2].get())
                throw std::runtime_error("Unexpected contact order after insertion");
    }
}

void Run(const std::string& order) {
    ChSystemNSC sys;
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    sys.SetGravitationalAcceleration(VNULL);
    auto material = std::make_shared<ChContactMaterialNSC>();
    material->SetFriction(0);
    material->SetRestitution(0);

    auto mesh = std::make_shared<ChTriangleMeshConnected>();
    mesh->GetCoordsVertices() = {{0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {1, 1, 0}, {0.5, 0.5, 0}};
    mesh->GetIndicesVertices() = {{0, 1, 4}, {1, 3, 4}, {3, 2, 4}, {2, 0, 4}};
    auto floor = std::make_shared<ChBody>();
    floor->SetFixed(true);
    floor->AddCollisionShape(std::make_shared<ChCollisionShapeTriangleMesh>(material, mesh, true, false, 1. / 32.));
    floor->GetCollisionModel()->SetEnvelope(0);
    floor->EnableCollision(true);

    auto box = std::make_shared<ChBody>();
    auto cylinder = std::make_shared<ChBody>();
    box->AddCollisionShape(std::make_shared<ChCollisionShapeBox>(material, V(0.5, 0.25, 0.375)));
    cylinder->AddCollisionShape(std::make_shared<ChCollisionShapeCylinder>(material, 0.1875, 0.5));
    for (const auto& body : {box, cylinder}) {
        body->SetMass(2.);
        body->SetInertiaXX({1, 1, 1});
        body->GetCollisionModel()->SetSafeMargin(0);
        body->GetCollisionModel()->SetEnvelope(0);
        body->GetCollisionModel()->SetFamily(1);
        body->GetCollisionModel()->DisallowCollisionsWith(1);
        body->EnableCollision(true);
    }
    for (char id : order)
        sys.AddBody(id == 'm' ? floor : (id == 'b' ? box : cylinder));

    // Inserting the mesh last reverses the first two primitive groups.
    // A discarded face can move another body's last slot into its place.
    const bool box_first = (order.find('b') < order.find('c')) != (order.back() == 'm');
    const std::array<int, 9> expected_groups = box_first ? std::array<int, 9>{2, 4, 5, 3, 6, 6, 6, 2, 7}
                                                        : std::array<int, 9>{2, 2, 2, 2, 5, 4, 4, 3, 6};
    std::array<std::array<Hit, 4>, 2> initial;
    for (int call = 0; call < 9; ++call) {
        const double bx = call == 1 ? 0.125 : (call == 5 ? 0.875 : 0.5);
        const double cx = call == 3 ? 0.125 : (call == 7 ? 0.875 : 0.5);
        box->SetPos({bx, 0.5, 0.1875 + 1. / 32. - 1. / 512.});
        cylinder->SetPos({cx, 0.5, 0.25 + 1. / 32. - 1. / 512.});
        const auto count = sys.ComputeCollisions();
        auto report = std::make_shared<Report>(floor.get());
        sys.GetContactContainer()->ReportAllContacts(report);
        const auto children = Identify(sys, *report, box.get(), cylinder.get());
        if (count != children.size() || count != report->hits.size())
            throw std::runtime_error("Inconsistent contact count");

        std::array<int, 2> faces{};
        int groups = 0;
        for (size_t i = 0; i < count; ++i) {
            const auto& hit = report->hits[i];
            if (!i || hit.body != report->hits[i - 1].body)
                ++groups;
            const bool cyl = hit.body == cylinder.get();
            const int child = children[i];
            if (faces[cyl] & (1 << child))
                throw std::runtime_error("Repeated contact on the same triangle");
            faces[cyl] |= 1 << child;
            auto& original = initial[cyl][child];
            if (!call)
                original = hit;
            else if ((cyl ? cx : bx) == 0.5 && (hit.mesh != original.mesh || hit.primitive != original.primitive ||
                                               hit.normal != original.normal || hit.gap != original.gap))
                throw std::runtime_error("Center contact geometry changed");
            std::cout << order << ',' << call << ',' << bx << ',' << cx << ',' << count << ',' << i << ','
                      << (cyl ? "cylinder" : "box") << ',' << child << ',' << hit.gap;
            xyz(hit.mesh);
            xyz(hit.primitive);
            xyz(hit.normal);
            std::cout << '\n';
        }
        // The box also reaches the top and bottom faces at the two side poses.
        if (faces[0] != (bx < 0.5 ? 0xd : bx > 0.5 ? 0x7 : 0xf) ||
            faces[1] != (cx < 0.5 ? 0x8 : cx > 0.5 ? 0x2 : 0xf))
            throw std::runtime_error("Unexpected set of contacting triangles");
        if (groups != expected_groups[call] || (!call && (report->hits.front().body == box.get()) != box_first))
            throw std::runtime_error("Unexpected interleaving of box and cylinder contacts");
    }
}

int main() {
    CheckAppend(false);
    CheckAppend(true);
    std::cout << std::setprecision(17)
              << "order,call,boxX,cylinderX,count,ordinal,primitive,child,gap,"
              << "meshX,meshY,meshZ,primitiveX,primitiveY,primitiveZ,nx,ny,nz\n";
    for (auto order : {"mbc", "mcb", "bmc", "cmb", "bcm", "cbm"})
        Run(order);
}
CPP

"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -I"$root/src/chrono/collision/bullet" -isystem "$eigen" \
    "$out/mesh-mixed-repeat.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/mesh-mixed-repeat"
"$out/mesh-mixed-repeat" > "$out/mixed.csv"
