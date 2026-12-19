#!/usr/bin/env bash
# Probe sphere-box, sphere-cylinder and capsule-cylinder contacts while a
# four-triangle mesh stays out of reach. Same single-precision Chrono_core
# build as mesh-primitive-order.sh.
#   bash src/tests/rust/mesh-direct-rounded.sh BUILD OUT
#   cmp OUT/rounded.csv rust/tests/mesh-direct-rounded.csv
# A is the sphere or capsule, B the box or cylinder. Reverse inserts B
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

cat > "$out/mesh-direct-rounded.cpp" <<'CPP'
#include "chrono/collision/ChCollisionShapeSphere.h"
#include "chrono/collision/ChCollisionShapeCapsule.h"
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
void CheckManifold(const ChSystemNSC& sys, const Report& report, bool reverse, double ea, double eb) {
    const auto bullet = std::static_pointer_cast<ChCollisionSystemBullet>(sys.GetCollisionSystem());
    auto dispatcher = bullet->GetBulletCollisionWorld()->getDispatcher();
    if (dispatcher->getNumManifolds() != 1)
        throw std::runtime_error("Expected a single direct pair");
    const auto* manifold = dispatcher->getManifoldByIndexInternal(0);
    if (manifold->getNumContacts() != static_cast<int>(report.hits.size()) ||
        manifold->getContactBreakingThreshold() != 0.3f * float(1. / 128. + eb))
        throw std::runtime_error("Unexpected direct contact manifold");
    for (int i = 0; i < manifold->getNumContacts(); ++i) {
        const auto& pt = manifold->getContactPoint(i);
        const auto& p = reverse ? pt.getPositionWorldOnB() : pt.getPositionWorldOnA();
        const auto& q = reverse ? pt.getPositionWorldOnA() : pt.getPositionWorldOnB();
        const auto& n = pt.m_normalWorldOnB;
        V normal(n.x(), n.y(), n.z());
        if (!reverse)
            normal = -normal;
        normal.Normalize();
        ChMatrix33<> plane;
        plane.SetFromAxisX(normal, VECT_Y);
        const auto& hit = report.hits[i];
        if (hit.a != V(p.x(), p.y(), p.z()) - normal * ea || hit.b != V(q.x(), q.y(), q.z()) + normal * eb ||
            hit.normal != plane.GetAxisX() || hit.gap != pt.getDistance() + ea + eb)
            throw std::runtime_error("Reported contact differs from Bullet manifold");
    }
}

void Run(const std::string& pair, bool reverse, bool padded) {
    const bool capsule = pair == "capsule-cylinder";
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
    if (pair == "sphere-box")
        b->AddCollisionShape(std::make_shared<ChCollisionShapeBox>(material, V(0.5, 0.375, 0.5)));
    else
        b->AddCollisionShape(std::make_shared<ChCollisionShapeCylinder>(material, 0.25, 0.5));
    b->GetCollisionModel()->SetSafeMargin(1. / 128.);
    a->GetCollisionModel()->SetEnvelope(ea);
    b->GetCollisionModel()->SetEnvelope(eb);
    for (const auto& body : {a, b}) {
        body->SetMass(2.);
        body->SetInertiaXX({1, 1, 1});
        body->EnableCollision(true);
    }
    sys.AddBody(reverse ? b : a);
    sys.AddBody(reverse ? a : b);

    // Approach, hold and slide, depart, then cross the opposite face.
    // Finish with an end cap and (for the capsule) a horizontal axis.
    struct Pose {
        V position;
        ChQuaternion<> rotation;
    };
    const double side = 0.375 - 1. / 256.;
    const double half = capsule ? 0.1875 : 0;
    const Pose far{{0.625, 0, 0}, QUNIT};
    const Pose contact{{side, 0, 0}, QUNIT};
    const Pose deep{VNULL, QUNIT};
    const std::array<Pose, 12> poses{{
        far,
        {{0.375 + 1. / 256., 0, 0}, QUNIT},
        contact,
        contact,
        {{side, 0.03125, 0}, QUNIT},
        {{side, 0.0625, 0}, QUNIT},
        far,
        {{-side, 0, 0}, QUNIT},
        deep,
        deep,
        {{0.0625, 0.03125, side + half}, QUNIT},
        {{side + half, 0, 0.0625}, capsule ? ChQuaternion<>(0.5, 0.5, 0.5, 0.5) : QUNIT},
    }};
    // The sphere-box pair retains a side witness alongside the new point
    // at the center. Both cylinder pairs report a small positive gap on
    // slide call 5, even with zero envelopes.
    const unsigned int central = pair == "sphere-box" ? 2 : 1;
    const std::array<unsigned int, 12> counts{0, padded, 1, 1, 1, 1, 0, 1, central, central, 1, 1};
    V side_normal;
    for (size_t call = 0; call < poses.size(); ++call) {
        const auto& pose = poses[call];
        const auto& q = pose.rotation;
        a->SetPos(pose.position);
        a->SetRot(q);
        const auto count = sys.ComputeCollisions();
        auto report = std::make_shared<Report>(a.get(), b.get());
        sys.GetContactContainer()->ReportAllContacts(report);
        if (count != counts[call] || count != report->hits.size())
            throw std::runtime_error("Inconsistent contact count");
        if (count) {
            CheckManifold(sys, *report, reverse, ea, eb);
            const auto& hit = report->hits.front();
            if ((hit.gap > 0) != (call == 1 || (call == 5 && pair != "sphere-box")))
                throw std::runtime_error("Unexpected separation");
            if (call == 7)
                side_normal = hit.normal;
            if (count == 2 && hit.normal != side_normal)
                throw std::runtime_error("Lost retained side contact");
        }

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
    for (auto pair : {"sphere-box", "sphere-cylinder", "capsule-cylinder"})
        for (bool reverse : {false, true})
            for (bool padded : {false, true})
                Run(pair, reverse, padded);
}
CPP

"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -I"$root/src/chrono/collision/bullet" -isystem "$eigen" \
    "$out/mesh-direct-rounded.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/mesh-direct-rounded"
"$out/mesh-direct-rounded" > "$out/rounded.csv"
