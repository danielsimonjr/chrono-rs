#!/usr/bin/env bash
# Enable box-cylinder contact as well as the two mesh pairs. This exercises
# the default Bullet convex-convex algorithm alongside both compound pairs.
# Same single-precision Chrono_core build as mesh-primitive-order.sh.
#   bash src/tests/rust/mesh-mixed-direct.sh BUILD OUT
#   cmp OUT/direct.csv rust/tests/mesh-mixed-direct.csv
#   cmp OUT/jump.csv rust/tests/mesh-mixed-jump.csv
# order gives insertion order; pair gives the direction of the witnesses
# and normal (m=mesh, b=box, c=cylinder). child is the triangle ID or -1
# for a direct cylinder-box contact. All bodies use the default family and
# mask. ComputeCollisions is called without advancing time.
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

cat > "$out/mesh-mixed-direct.cpp" <<'CPP'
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
    std::string pair;
    V a, b, normal;
    double gap;
};

struct Report : ChContactContainer::ReportContactCallback {
    ChBody* floor;
    ChBody* box;
    ChBody* cylinder;
    std::vector<Hit> hits;
    Report(ChBody* floor, ChBody* box, ChBody* cylinder) : floor(floor), box(box), cylinder(cylinder) {}

    bool OnReportContact(const V& p, const V& q, const ChMatrix33<>& plane, double gap, double,
                         const V&, const V&, ChContactable* A, ChContactable* B, int) override {
        const bool swap = B == floor || (A == box && B == cylinder);
        auto a = swap ? B : A;
        auto b = swap ? A : B;
        std::string pair;
        if (a == floor && b == box)
            pair = "mb";
        else if (a == floor && b == cylinder)
            pair = "mc";
        else if (a == cylinder && b == box)
            pair = "cb";
        else
            throw std::runtime_error("Unexpected body pair");
        const V n = plane.GetAxisX();
        hits.push_back({pair, swap ? q : p, swap ? p : q, swap ? -n : n, gap});
        return true;
    }
};

void xyz(const V& p) {
    std::cout << ',' << p.x() << ',' << p.y() << ',' << p.z();
}

// Check report order independently against the global Bullet dispatcher.
// The direct manifold may hold the box as body A; always export cylinder A.
std::vector<int> Identify(const ChSystemNSC& sys, const Report& report, size_t call, bool box_first, bool jump) {
    const auto bullet = std::static_pointer_cast<ChCollisionSystemBullet>(sys.GetCollisionSystem());
    auto dispatcher = bullet->GetBulletCollisionWorld()->getDispatcher();
    std::vector<int> children;
    int direct = 0;
    for (int slot = 0; slot < dispatcher->getNumManifolds(); ++slot) {
        const auto* manifold = dispatcher->getManifoldByIndexInternal(slot);
        const auto* a = manifold->getBody0()->getCollisionShape();
        const auto* b = manifold->getBody1()->getCollisionShape();
        const bool mesh = a->isCompound();
        const bool swap = a->getShapeType() == BOX_SHAPE_PROXYTYPE;
        if (!mesh) {
            ++direct;
            // After the first impact the dispatcher keeps the direct slot,
            // including both separated poses with no remaining points.
            const std::array<int, 11> counts{0, 1, 1, 1, 1, 0, 1, 2, 2, 0, 1};
            if (swap != box_first || (!jump && manifold->getNumContacts() != counts[call]) ||
                manifold->getContactBreakingThreshold() != 0.3f / 128)
                throw std::runtime_error("Unexpected direct contact manifold");
        }
        const auto pair = mesh ? (b->getShapeType() == BOX_SHAPE_PROXYTYPE ? "mb" : "mc") : "cb";
        for (int j = 0; j < manifold->getNumContacts(); ++j) {
            const auto& pt = manifold->getContactPoint(j);
            const auto& p = pt.getPositionWorldOnA();
            const auto& q = pt.getPositionWorldOnB();
            const auto& n = pt.m_normalWorldOnB;
            V pa(p.x(), p.y(), p.z());
            V pb(q.x(), q.y(), q.z());
            V normal(-n.x(), -n.y(), -n.z());
            normal.Normalize();
            ChMatrix33<> plane;
            plane.SetFromAxisX(normal, VECT_Y);
            normal = plane.GetAxisX();
            const auto& hit = report.hits.at(children.size());
            if (hit.pair != pair || hit.a != (swap ? pb : pa) || hit.b != (swap ? pa : pb) ||
                hit.gap != pt.getDistance() || hit.normal != (swap ? -normal : normal))
                throw std::runtime_error("Reported contact differs from Bullet manifold");
            if (mesh && (pt.m_index0 < 0 || pt.m_index0 >= 4))
                throw std::runtime_error("Invalid triangle ID");
            children.push_back(mesh ? pt.m_index0 : -1);
        }
    }
    if (!jump && direct != (call ? 1 : 0))
        throw std::runtime_error("Unexpected direct manifold lifetime");
    return children;
}

void Run(const std::string& order, bool jump) {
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
        body->GetCollisionModel()->SetSafeMargin(1. / 128.);
        body->GetCollisionModel()->SetEnvelope(0);
        body->EnableCollision(true);
    }
    for (char id : order)
        sys.AddBody(id == 'm' ? floor : (id == 'b' ? box : cylinder));

    // Begin apart. Overlap the +X side by 1/256 m, hold and slide, then
    // separate. Approach the opposite side and test a deep central overlap.
    struct Pose {
        double bx, cx, cy;
    };
    const Pose side{0.25, 0.68359375, 0.5};
    const Pose separated{0.25, 0.75, 0.5};
    const Pose center{0.5, 0.5, 0.5};
    std::vector<Pose> poses{separated, side, side, Pose{side.bx, side.cx, 0.53125},
                                     Pose{side.bx, side.cx, 0.5625}, separated, Pose{0.75, 0.31640625, 0.5},
                                     center, center, Pose{0.75, 0.25, 0.5}, center};
    std::vector<unsigned int> counts{7, 9, 9, 9, 9, 7, 9, 10, 10, 7, 9};
    if (jump) {
        // Teleport through the box. When the mesh was inserted last,
        // broadphase cleanup reaches the separated pair immediately.
        const Pose far{0.5, 4., 0.5};
        poses = {Pose{0.75, 0.31640625, 0.5}, center, far, far, center};
        const unsigned int retained = order.back() != 'm';
        counts = {9, 10, 4 + retained, 4 + retained, 9 + retained};
    }
    const bool box_first = order.find('b') < order.find('c');
    V side_normal;
    Hit deep{};
    for (size_t call = 0; call < poses.size(); ++call) {
        const auto [bx, cx, cy] = poses[call];
        box->SetPos({bx, 0.5, 0.1875 + 1. / 32. - 1. / 512.});
        cylinder->SetPos({cx, cy, 0.25 + 1. / 32. - 1. / 512.});
        const auto count = sys.ComputeCollisions();
        auto report = std::make_shared<Report>(floor.get(), box.get(), cylinder.get());
        sys.GetContactContainer()->ReportAllContacts(report);
        const auto children = Identify(sys, *report, call, box_first, jump);
        if (count != counts[call] || count != children.size() || count != report->hits.size())
            throw std::runtime_error("Inconsistent contact count");

        for (size_t i = 0; i < count; ++i) {
            const auto& hit = report->hits[i];
            // In deep overlap the side witness precedes a new point along
            // -Y. Reentering from separation leaves only the new point.
            if (!jump && hit.pair == "cb") {
                if (call < 5 ? i != 8 : (i < 7 || i + 1 >= count))
                    throw std::runtime_error("Unexpected direct contact order");
                if (call == 6)
                    side_normal = hit.normal;
                if ((call == 7 || call == 8) && i == 7 && hit.normal != side_normal)
                    throw std::runtime_error("Lost the retained side contact");
                if (call == 7 && i == 8)
                    deep = hit;
                if ((call == 8 && i == 8) || call == 10) {
                    if (deep.normal.y() > -0.99 || hit.a != deep.a || hit.b != deep.b ||
                        hit.normal != deep.normal || hit.gap != deep.gap)
                        throw std::runtime_error("Unexpected central contact");
                }
            }
            std::cout << order << ',' << call << ',' << bx << ',' << cx << ',' << cy << ',' << count << ','
                      << i << ',' << hit.pair << ',' << children[i] << ',' << hit.gap;
            xyz(hit.a);
            xyz(hit.b);
            xyz(hit.normal);
            std::cout << '\n';
        }
    }
}

int main(int argc, char** argv) {
    std::cout << std::setprecision(17)
              << "order,call,boxX,cylinderX,cylinderY,count,ordinal,pair,child,gap,"
              << "ax,ay,az,bx,by,bz,nx,ny,nz\n";
    for (auto order : {"mbc", "mcb", "bmc", "cmb", "bcm", "cbm"})
        Run(order, argc > 1 && std::string(argv[1]) == "--jump");
}
CPP

"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -I"$root/src/chrono/collision/bullet" -isystem "$eigen" \
    "$out/mesh-mixed-direct.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/mesh-mixed-direct"
"$out/mesh-mixed-direct" > "$out/direct.csv"
"$out/mesh-mixed-direct" --jump > "$out/jump.csv"
