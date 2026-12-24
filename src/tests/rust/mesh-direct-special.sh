#!/usr/bin/env bash
# Probe specialized sphere and capsule contacts while a four-triangle
# mesh stays out of reach. Same single-precision Chrono_core build as
# mesh-primitive-order.sh.
#   bash src/tests/rust/mesh-direct-special.sh BUILD OUT
#   cmp OUT/special.csv rust/tests/mesh-direct-special.csv
# A is a sphere or capsule. B is a sphere, capsule or box. Reverse inserts B
# before A. Witnesses and normals are always reported from A to B. Only
# A moves, with position and scalar-first orientation in each row.
# Empty contact lists have ordinal -1 and zeros in the witness columns.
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

cat > "$out/mesh-direct-special.cpp" <<'CPP'
#include "chrono/collision/ChCollisionShapeSphere.h"
#include "chrono/collision/ChCollisionShapeCapsule.h"
#include "chrono/collision/ChCollisionShapeBox.h"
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
    V a, b, normal;
    double gap;
};

struct Report : ChContactContainer::ReportContactCallback {
    ChBody* a;
    ChBody* b;
    std::vector<Hit> hits;

    Report(ChBody* a, ChBody* b) : a(a), b(b) {}

    bool OnReportContact(const V& p, const V& q, const ChMatrix33<>& plane, double gap, double,
                         const V&, const V&, ChContactable* A, ChContactable* B, int) override {
        if (A == a && B == b)
            hits.push_back({p, q, plane.GetAxisX(), gap});
        else if (A == b && B == a)
            hits.push_back({q, p, -plane.GetAxisX(), gap});
        else
            throw std::runtime_error("Unexpected mesh contact");
        return true;
    }
};

void xyz(const V& p) {
    std::cout << ',' << p.x() << ',' << p.y() << ',' << p.z();
}

// Verify the raw Bullet order and Chrono's envelope corrections on both
// new and retained witnesses, independent of the report callback.
void CheckManifold(const ChSystemNSC& sys, const Report& report, bool reverse, bool box, double ea, double eb,
                   int expected) {
    const auto bullet = std::static_pointer_cast<ChCollisionSystemBullet>(sys.GetCollisionSystem());
    auto dispatcher = bullet->GetBulletCollisionWorld()->getDispatcher();
    if (dispatcher->getNumManifolds() != (expected < 0 ? 0 : 1))
        throw std::runtime_error("Unexpected direct manifold lifetime");
    if (expected < 0)
        return;
    const auto* manifold = dispatcher->getManifoldByIndexInternal(0);
    const auto threshold = 0.3f * float(box ? 1. / 128. + eb : 0.125 + ea);
    if (manifold->getContactBreakingThreshold() != threshold || manifold->getNumContacts() != expected)
        throw std::runtime_error("Unexpected contact threshold or manifold size");
    // Chrono's capsule-box handler always creates the manifold with
    // capsule first, including when the box was inserted first.
    const bool swap = reverse && !box;
    const double margin_a = report.a->GetCollisionModel()->GetSafeMargin();
    const double margin_b = report.b->GetCollisionModel()->GetSafeMargin();
    size_t emitted = 0;
    for (int i = 0; i < manifold->getNumContacts(); ++i) {
        const auto& pt = manifold->getContactPoint(i);
        if (pt.getDistance() >= margin_a + margin_b)
            continue;
        const auto& p = swap ? pt.getPositionWorldOnB() : pt.getPositionWorldOnA();
        const auto& q = swap ? pt.getPositionWorldOnA() : pt.getPositionWorldOnB();
        const auto& n = pt.m_normalWorldOnB;
        V normal(n.x(), n.y(), n.z());
        if (!swap)
            normal = -normal;
        normal.Normalize();
        ChMatrix33<> plane;
        plane.SetFromAxisX(normal, VECT_Y);
        const auto& hit = report.hits.at(emitted++);
        if (hit.a != V(p.x(), p.y(), p.z()) - normal * ea || hit.b != V(q.x(), q.y(), q.z()) + normal * eb ||
            hit.normal != plane.GetAxisX() || hit.gap != pt.getDistance() + ea + eb)
            throw std::runtime_error("Reported contact differs from Bullet manifold");
    }
    if (emitted != report.hits.size())
        throw std::runtime_error("Inconsistent report size");
}

void Run(const std::string& pair, bool reverse, bool padded) {
    const bool capsule = pair == "capsule-capsule" || pair == "capsule-box";
    const bool box = pair == "capsule-box";
    const bool sphere = pair == "sphere-sphere";
    const double ea = padded ? 1. / 256. : 0;
    const double eb = padded ? 1. / 512. : 0;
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
    floor->SetPos({0, 0, -4});
    sys.AddBody(floor);

    auto a = std::make_shared<ChBody>();
    auto b = std::make_shared<ChBody>();
    if (capsule)
        a->AddCollisionShape(std::make_shared<ChCollisionShapeCapsule>(material, 0.125, 0.375));
    else
        a->AddCollisionShape(std::make_shared<ChCollisionShapeSphere>(material, 0.125));
    if (box) {
        b->AddCollisionShape(std::make_shared<ChCollisionShapeBox>(material, V(0.5, 0.375, 0.5)));
        b->GetCollisionModel()->SetSafeMargin(1. / 128.);
    } else if (sphere) {
        b->AddCollisionShape(std::make_shared<ChCollisionShapeSphere>(material, 0.1875));
    } else {
        b->AddCollisionShape(std::make_shared<ChCollisionShapeCapsule>(material, 0.1875, 0.5));
    }
    a->GetCollisionModel()->SetEnvelope(ea);
    b->GetCollisionModel()->SetEnvelope(eb);
    for (const auto& body : {a, b}) {
        body->SetMass(2.);
        body->SetInertiaXX({1, 1, 1});
        body->EnableCollision(true);
    }
    sys.AddBody(reverse ? b : a);
    sys.AddBody(reverse ? a : b);

    // Approach exact tangency, hold at slight overlap, then slide and
    // separate. Return from the other side before coinciding the centers
    // and testing both parallel and perpendicular axes. Finish off-axis.
    struct Pose {
        V position;
        ChQuaternion<> rotation;
    };
    const double touch = box ? 0.375 : 0.3125;
    const double side = touch - 1. / 256.;
    const double end = side + (capsule ? 0.1875 : 0) + (sphere || box ? 0 : 0.25);
    const Pose far{{0.875, 0, 0}, QUNIT};
    const Pose contact{{side, 0, 0}, QUNIT};
    const Pose deep{VNULL, QUNIT};
    const ChQuaternion<> along_x(0.5, 0.5, 0.5, 0.5);
    const std::array<Pose, 16> poses{{
        far,
        {{touch + 1. / 256., 0, 0}, QUNIT},
        {{touch, 0, 0}, QUNIT},
        contact,
        contact,
        {{side, 0, 0.09375}, QUNIT},
        {{touch + 0.03125, 0, 0}, QUNIT},
        far,
        {{-side, 0, 0}, QUNIT},
        deep,
        deep,
        {VNULL, along_x},
        far,
        {{0, 0, end}, QUNIT},
        {{0.0625, 0.296875, 0.09375}, along_x},
        {{side, 0.09375, 0.125}, QuatFromAngleY(0.25)},
    }};
    // Expected raw point counts, with -1 for an absent manifold. At the
    // coincident centers the capsule pairs can retain the side contact
    // alongside the new one from the degenerate normal.
    const int near = padded ? 1 : -1;
    const int center = capsule || reverse ? 2 : 1;
    std::array<int, 16> raw{-1, near, 1, 1, 1, 1, 1, -1, 1, center, center, 1, -1, 1, 1, 1};
    if (sphere)
        raw = {-1, near, 1, 1, 1, 0, 0, -1, 1, 1, 1, 1, -1, 1, padded, 0};
    if (box)
        raw = {-1, padded ? 2 : -1, padded ? 2 : 0, 2, 2, padded ? 3 : 2, 0, -1, 2, 2, 2, 0, -1, 1, 2, 2};
    for (size_t call = 0; call < poses.size(); ++call) {
        const auto& pose = poses[call];
        const auto& q = pose.rotation;
        a->SetPos(pose.position);
        a->SetRot(q);
        const auto count = sys.ComputeCollisions();
        auto report = std::make_shared<Report>(a.get(), b.get());
        sys.GetContactContainer()->ReportAllContacts(report);
        CheckManifold(sys, *report, reverse, box, ea, eb, raw[call]);
        // At call 6 the physical gap of 1/32 m passes Bullet's threshold,
        // but exceeds the two capsules' combined safe margins. Replacing
        // one with a sphere increases the cutoff and reports that point.
        const bool filtered = pair == "capsule-capsule" && call == 6;
        const unsigned int expected = raw[call] < 0 || filtered ? 0 : raw[call];
        if (count != expected || count != report->hits.size())
            throw std::runtime_error("Inconsistent contact count");

        auto prefix = [&] {
            std::cout << pair << ',' << reverse << ',' << ea << ',' << eb << ',' << call;
            xyz(pose.position);
            std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3() << ',' << count << ',';
        };
        if (!count) {
            prefix();
            std::cout << "-1,0,0,0,0,0,0,0,0,0,0\n";
        }
        for (size_t i = 0; i < count; ++i) {
            prefix();
            const auto& hit = report->hits[i];
            std::cout << i << ',' << hit.gap;
            xyz(hit.a);
            xyz(hit.b);
            xyz(hit.normal);
            std::cout << '\n';
        }
    }
}

int main() {
    std::cout << std::setprecision(17)
              << "pair,reverse,envelopeA,envelopeB,call,x,y,z,qw,qx,qy,qz,count,ordinal,gap,ax,ay,az,bx,by,bz,nx,ny,nz\n";
    for (auto pair : {"sphere-sphere", "sphere-capsule", "capsule-capsule", "capsule-box"})
        for (bool reverse : {false, true})
            for (bool padded : {false, true})
                Run(pair, reverse, padded);
}
CPP

"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -I"$root/src/chrono/collision/bullet" -isystem "$eigen" \
    "$out/mesh-direct-special.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/mesh-direct-special"
"$out/mesh-direct-special" > "$out/special.csv"
