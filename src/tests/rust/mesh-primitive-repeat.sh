#!/usr/bin/env bash
# Repeat collision detection without integrating, using the four-face fan
# and primitives from mesh-primitive-order.sh. Same Chrono_core build.
#   bash src/tests/rust/mesh-primitive-repeat.sh BUILD OUT
#   cmp OUT/repeat.csv rust/tests/mesh-primitive-repeat.csv
# offset moves the shared vertex 1/32 m along X. reverse adds the primitive
# first. margin rounds the primitive. Calls 0..3 repeat the same pose. Call 4
# lifts the primitive 1 m. Calls 5..9 return to center, then move left, center,
# right and center. The two partial overlaps change the order of the contacts.
# Empty calls have ordinal and child -1 with zero contact fields.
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

cat > "$out/mesh-primitive-repeat.cpp" <<'CPP'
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

// Chrono reports persistent manifolds in dispatcher slot order. Check each
// pair of witnesses after envelope correction before accepting its child ID.
std::vector<int> Identify(const ChSystemNSC& sys, const Report& report, double envelope) {
    const auto bullet = std::static_pointer_cast<ChCollisionSystemBullet>(sys.GetCollisionSystem());
    auto dispatcher = bullet->GetBulletCollisionWorld()->getDispatcher();
    std::vector<int> children;
    for (int slot = 0; slot < dispatcher->getNumManifolds(); ++slot) {
        const auto* manifold = dispatcher->getManifoldByIndexInternal(slot);
        if (!manifold->getBody0()->getCollisionShape()->isCompound() || manifold->getBody1()->getCollisionShape()->isCompound())
            throw std::runtime_error("Expected the mesh as body A");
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
            if (hit.mesh != V(a.x(), a.y(), a.z()) - normal * envelope ||
                hit.primitive != V(b.x(), b.y(), b.z()) + normal * envelope ||
                hit.gap != pt.getDistance() + 2 * envelope || hit.normal != plane.GetAxisX())
                throw std::runtime_error("Reported contact differs from Bullet manifold");
            if (pt.m_index0 < 0 || pt.m_index0 >= 4)
                throw std::runtime_error("Invalid triangle ID");
            children.push_back(pt.m_index0);
        }
    }
    return children;
}

void Run(bool cylinder, bool reverse, bool offset, bool rounded) {
    const double margin = rounded ? 1. / 128. : 0;
    const double envelope = rounded ? 1. / 512. : 0;
    ChSystemNSC sys;
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    sys.SetGravitationalAcceleration(VNULL);
    auto material = std::make_shared<ChContactMaterialNSC>();
    material->SetFriction(0);
    material->SetRestitution(0);

    auto mesh = std::make_shared<ChTriangleMeshConnected>();
    mesh->GetCoordsVertices() = {{0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {1, 1, 0}, {offset ? 17. / 32. : 0.5, 0.5, 0}};
    mesh->GetIndicesVertices() = {{0, 1, 4}, {1, 3, 4}, {3, 2, 4}, {2, 0, 4}};
    auto floor = std::make_shared<ChBody>();
    floor->SetFixed(true);
    floor->AddCollisionShape(std::make_shared<ChCollisionShapeTriangleMesh>(material, mesh, true, false, 1. / 32.));
    floor->GetCollisionModel()->SetEnvelope(envelope);
    floor->EnableCollision(true);

    auto body = std::make_shared<ChBody>();
    body->SetMass(2.);
    body->SetInertiaXX({1, 1, 1});
    if (cylinder)
        body->AddCollisionShape(std::make_shared<ChCollisionShapeCylinder>(material, 0.1875, 0.5));
    else
        body->AddCollisionShape(std::make_shared<ChCollisionShapeBox>(material, V(0.5, 0.25, 0.375)));
    body->GetCollisionModel()->SetSafeMargin(margin);
    body->GetCollisionModel()->SetEnvelope(envelope);
    body->EnableCollision(true);
    sys.AddBody(reverse ? body : floor);
    sys.AddBody(reverse ? floor : body);

    const double z = (cylinder ? 0.25 : 0.1875) + 1. / 32. - 1. / 512.;
    const std::array<double, 10> positions{0.5, 0.5, 0.5, 0.5, 0.5, 0.5, 0.125, 0.5, 0.875, 0.5};
    const std::string fresh = offset ? "1320" : "3210";
    const std::array<std::string, 10> order{
        fresh, fresh, fresh, fresh, "", fresh,
        cylinder || offset ? "3" : "320", offset ? "0321" : "3201",
        cylinder ? "1" : (offset ? "012" : "120"), offset ? "0123" : "1203"};
    std::array<Hit, 4> initial;
    for (size_t call = 0; call < positions.size(); ++call) {
        const double x = positions[call];
        body->SetPos({x, 0.5, z + (call == 4 ? 1 : 0)});
        const auto count = sys.ComputeCollisions();
        auto report = std::make_shared<Report>(floor.get());
        sys.GetContactContainer()->ReportAllContacts(report);
        const auto children = Identify(sys, *report, envelope);
        if (count != children.size() || count != report->hits.size() || count != order[call].size())
            throw std::runtime_error("Inconsistent contact count");
        auto prefix = [&] {
            std::cout << (cylinder ? "cylinder" : "box") << ',' << offset << ',' << reverse << ','
                      << margin << ',' << envelope << ',' << envelope << ',' << call << ',' << x << ',' << count;
        };
        if (!count) {
            prefix();
            std::cout << ",-1,-1,0,0,0,0,0,0,0,0,0,0\n";
        }
        for (size_t i = 0; i < count; ++i) {
            const auto& hit = report->hits[i];
            if (children[i] != order[call][i] - '0')
                throw std::runtime_error("Unexpected triangle order");
            // At center, compare by face even when dispatcher slots changed.
            auto& original = initial[children[i]];
            if (!call)
                original = hit;
            else if (x == 0.5 && (hit.mesh != original.mesh || hit.primitive != original.primitive ||
                                  hit.normal != original.normal || hit.gap != original.gap))
                throw std::runtime_error("Repeated contact geometry changed");
            prefix();
            std::cout << ',' << i << ',' << children[i] << ',' << hit.gap;
            xyz(hit.mesh);
            xyz(hit.primitive);
            xyz(hit.normal);
            std::cout << '\n';
        }
    }
}

int main() {
    std::cout << std::setprecision(17)
              << "primitive,offset,reverse,margin,meshEnvelope,primitiveEnvelope,call,x,count,ordinal,child,"
              << "gap,meshX,meshY,meshZ,primitiveX,primitiveY,primitiveZ,nx,ny,nz\n";
    for (bool cylinder : {false, true})
        for (bool offset : {false, true})
            for (bool reverse : {false, true})
                for (bool rounded : {false, true})
                    Run(cylinder, reverse, offset, rounded);
}
CPP

"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -I"$root/src/chrono/collision/bullet" -isystem "$eigen" \
    "$out/mesh-primitive-repeat.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/mesh-primitive-repeat"
"$out/mesh-primitive-repeat" > "$out/repeat.csv"
