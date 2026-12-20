#!/usr/bin/env bash
# Move a connected mesh, a sphere and a capsule through repeated collision
# checks. Same single-precision Chrono_core build as mesh-primitive-order.sh.
#   bash src/tests/rust/mesh-rounded-repeat.sh BUILD OUT
#   cmp OUT/rounded.csv rust/tests/mesh-rounded-repeat.csv
# order gives insertion order (m=mesh, s=sphere, c=capsule). All three bodies
# are dynamic. The mesh is family 0, mask 0x7fff. Both primitives use family
# 1, mask 0x7ffd. Calls prescribe world centers and capsule orientation (wxyz)
# without integrating time. Witness A is on the mesh, B on the primitive.
# Empty calls have ordinal and child -1 and zero contact fields.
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

cat > "$out/mesh-rounded-repeat.cpp" <<'CPP'
#include "chrono/collision/ChCollisionShapeSphere.h"
#include "chrono/collision/ChCollisionShapeCapsule.h"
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
            throw std::runtime_error("Unexpected sphere-capsule contact");
        return true;
    }
};

void xyz(const V& p) {
    std::cout << ',' << p.x() << ',' << p.y() << ',' << p.z();
}

// Verify each child ID against Chrono's envelope-corrected witnesses in
// the same order as the Bullet dispatcher. Seam positions can coincide.
std::vector<int> Identify(const ChSystemNSC& sys, const Report& report, ChBody* sphere, ChBody* capsule) {
    const auto bullet = std::static_pointer_cast<ChCollisionSystemBullet>(sys.GetCollisionSystem());
    auto dispatcher = bullet->GetBulletCollisionWorld()->getDispatcher();
    std::vector<int> children;
    for (int slot = 0; slot < dispatcher->getNumManifolds(); ++slot) {
        const auto* manifold = dispatcher->getManifoldByIndexInternal(slot);
        if (!manifold->getBody0()->getCollisionShape()->isCompound())
            throw std::runtime_error("Expected the mesh as body A");
        auto shape = manifold->getBody1()->getCollisionShape()->getShapeType();
        if (shape != SPHERE_SHAPE_PROXYTYPE && shape != CAPSULE_SHAPE_PROXYTYPE)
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
            const auto* primitive = shape == SPHERE_SHAPE_PROXYTYPE ? sphere : capsule;
            const double em = report.floor->GetCollisionModel()->GetEnvelope();
            const double ep = primitive->GetCollisionModel()->GetEnvelope();
            if (hit.body != primitive || hit.mesh != V(a.x(), a.y(), a.z()) - normal * em ||
                hit.primitive != V(b.x(), b.y(), b.z()) + normal * ep ||
                hit.gap != pt.getDistance() + em + ep || hit.normal != plane.GetAxisX())
                throw std::runtime_error("Reported contact differs from Bullet manifold");
            if (pt.m_index0 < 0 || pt.m_index0 >= 4)
                throw std::runtime_error("Invalid triangle ID");
            children.push_back(pt.m_index0);
        }
    }
    return children;
}

void Run(const std::string& order, bool padded) {
    const double em = padded ? 1. / 512. : 0;
    const double ep = padded ? 1. / 256. : 0;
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
    floor->SetMass(2.);
    floor->SetInertiaXX({1, 1, 1});
    floor->AddCollisionShape(std::make_shared<ChCollisionShapeTriangleMesh>(material, mesh, false, false, 1. / 32.));
    floor->GetCollisionModel()->SetEnvelope(em);
    floor->EnableCollision(true);

    auto sphere = std::make_shared<ChBody>();
    auto capsule = std::make_shared<ChBody>();
    sphere->AddCollisionShape(std::make_shared<ChCollisionShapeSphere>(material, 0.1875));
    capsule->AddCollisionShape(std::make_shared<ChCollisionShapeCapsule>(material, 0.125, 0.375));
    for (const auto& body : {sphere, capsule}) {
        body->SetMass(2.);
        body->SetInertiaXX({1, 1, 1});
        body->GetCollisionModel()->SetEnvelope(ep);
        body->GetCollisionModel()->SetFamily(1);
        body->GetCollisionModel()->DisallowCollisionsWith(1);
        body->EnableCollision(true);
    }
    for (char id : order)
        sys.AddBody(id == 'm' ? floor : (id == 's' ? sphere : capsule));

    // A small penetration at the center, changes of support near the sides,
    // a positive gap within the summed envelopes, and a full separation.
    struct Pose {
        V mesh, sphere, capsule;
        ChQuaternion<> rotation;
    };
    const ChQuaternion<> along_x(0.5, 0.5, 0.5, 0.5), along_y(0.5, -0.5, -0.5, -0.5);
    const double sz = 0.1875 + 1. / 32. - 1. / 512.;
    const double cz = 0.125 + 1. / 32. - 1. / 512.;
    const Pose center{VNULL, {0.5, 0.5, sz}, {0.5, 0.5, cz + 0.1875}, QUNIT};
    const Pose side{VNULL, {0.125, 0.5, sz}, {0.5, 0.5, cz}, along_x};
    const auto tilt = QuatFromAngleY(0.125);
    const std::array<Pose, 12> poses{{
        center,
        side,
        side,
        {{0.0625, -0.03125, 1. / 512.}, {0.5, 0.5, sz}, {0.5, 0.5, cz}, along_x},
        {{-0.0625, 0.03125, 1. / 512.}, {0.5, 0.5, sz}, {0.5, 0.5, cz}, along_y},
        {{0, 0, -3. / 512.}, center.sphere, center.capsule, QUNIT},
        {VNULL, {0.875, 0.5, sz}, V(0.5, 0.5, cz) + 0.1875 * tilt.Rotate(VECT_Z), tilt},
        {VNULL, center.sphere, {0.125, 0.5, cz}, along_y},
        {VNULL, {0.5, 0.875, sz}, {0.875, 0.5, cz}, along_y},
        {{0, 0, -0.25}, center.sphere, center.capsule, QUNIT},
        center,
        {VNULL, center.sphere, {0.5, 0.5, cz}, along_y},
    }};
    const unsigned int near = padded ? 8 : 0;
    const std::array<unsigned int, 12> counts{8, 5, 5, 8, 8, near, 5, 5, 2, 0, 8, 8};
    // At translated poses 3 and 4, contacts near the seam can be
    // separated by small positive gaps even with zero envelopes.
    const std::array<unsigned int, 12> positive{0, 0, 0, 2, 3, near, 0, 0, 0, 0, 0, 0};
    std::array<std::array<Hit, 4>, 2> initial;
    for (size_t call = 0; call < poses.size(); ++call) {
        const auto& pose = poses[call];
        floor->SetPos(pose.mesh);
        sphere->SetPos(pose.sphere);
        capsule->SetPos(pose.capsule);
        capsule->SetRot(pose.rotation);
        const auto count = sys.ComputeCollisions();
        auto report = std::make_shared<Report>(floor.get());
        sys.GetContactContainer()->ReportAllContacts(report);
        const auto children = Identify(sys, *report, sphere.get(), capsule.get());
        if (count != counts[call] || count != children.size() || count != report->hits.size())
            throw std::runtime_error("Inconsistent contact count");
        auto prefix = [&] {
            std::cout << order << ',' << em << ',' << ep << ',' << ep << ',' << call;
            xyz(pose.mesh);
            xyz(pose.sphere);
            xyz(pose.capsule);
            const auto& q = pose.rotation;
            std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3() << ',' << count;
        };
        if (!count) {
            prefix();
            std::cout << ",-1,none,-1,0,0,0,0,0,0,0,0,0,0\n";
        }
        unsigned int separated = 0;
        std::array<int, 2> seen{};
        for (size_t i = 0; i < count; ++i) {
            const auto& hit = report->hits[i];
            const bool cap = hit.body == capsule.get();
            const int child = children[i];
            if (seen[cap] & (1 << child))
                throw std::runtime_error("Repeated triangle for one primitive");
            seen[cap] |= 1 << child;
            separated += hit.gap > 0;
            // A complete separation can change the pair order on return,
            // but each face must report exactly the original witnesses.
            auto& original = initial[cap][child];
            if (call == 0)
                original = hit;
            if (call == 10 && (hit.mesh != original.mesh || hit.primitive != original.primitive ||
                               hit.normal != original.normal || hit.gap != original.gap))
                throw std::runtime_error("Changed geometry after return");
            prefix();
            std::cout << ',' << i << ',' << (cap ? "capsule" : "sphere") << ',' << child << ',' << hit.gap;
            xyz(hit.mesh);
            xyz(hit.primitive);
            xyz(hit.normal);
            std::cout << '\n';
        }
        if (separated != positive[call])
            throw std::runtime_error("Unexpected number of separated witnesses");
    }
}

int main() {
    std::cout << std::setprecision(17)
              << "order,meshEnvelope,sphereEnvelope,capsuleEnvelope,call,mx,my,mz,sx,sy,sz,cx,cy,cz,qw,qx,qy,qz,"
              << "count,ordinal,primitive,child,gap,ax,ay,az,bx,by,bz,nx,ny,nz\n";
    for (auto order : {"msc", "mcs", "smc", "cms", "scm", "csm"})
        for (bool padded : {false, true})
            Run(order, padded);
}
CPP

"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -I"$root/src/chrono/collision/bullet" -isystem "$eigen" \
    "$out/mesh-rounded-repeat.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/mesh-rounded-repeat"
"$out/mesh-rounded-repeat" > "$out/rounded.csv"
