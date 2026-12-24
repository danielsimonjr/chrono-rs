#!/usr/bin/env bash
# Exercise two primitives sharing a mesh, with both mesh contacts and the
# direct pair enabled. Bullet handles boxes with its box-box algorithm and
# cylinders and mixed pairs with the default convex-convex algorithm.
# Same single-precision Chrono_core build as mesh-primitive-order.sh.
#   bash src/tests/rust/mesh-mixed-direct.sh BUILD OUT
#   cmp OUT/direct.csv rust/tests/mesh-mixed-direct.csv
#   cmp OUT/jump.csv rust/tests/mesh-mixed-jump.csv
#   cmp OUT/boxes.csv rust/tests/mesh-mixed-boxes.csv
#   cmp OUT/cylinders.csv rust/tests/mesh-mixed-cylinders.csv
# order gives insertion order. In direct and jump, m=mesh, b=box, c=cylinder.
# In boxes and cylinders, a and b denote the first and second shape sizes.
# rotated turns b by 0.125 rad around Z (boxes) or Y (cylinders).
# pair gives the direction of the witnesses and normal, with mesh first for
# mesh pairs, cylinder first for mixed pairs, and earlier body first for
# like pairs. child is the triangle ID or -1 for a direct contact.
# All bodies use the default family and mask. No time integration.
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

enum class Scenario { Direct, Jump, Boxes, Cylinders };

struct Hit {
    std::string pair;
    V a, b, normal;
    double gap;
};

struct Report : ChContactContainer::ReportContactCallback {
    std::array<ChBody*, 3> bodies;
    std::string names;
    std::string direct;
    std::vector<Hit> hits;

    Report(ChBody* floor, ChBody* first, ChBody* second, const std::string& order, bool alike)
        : bodies{floor, first, second}, names(alike ? "mab" : "mbc"),
          direct(!alike ? "cb" : (order.find('a') < order.find('b') ? "ab" : "ba")) {}

    char Name(ChContactable* body) const {
        for (size_t i = 0; i < bodies.size(); ++i)
            if (body == bodies[i])
                return names[i];
        throw std::runtime_error("Unknown Chrono contact body");
    }

    char Name(const cbtCollisionObject* object) const {
        const auto* model = static_cast<const ChCollisionModelBullet*>(object->getUserPointer());
        for (size_t i = 0; i < bodies.size(); ++i)
            if (model == bodies[i]->GetCollisionModel()->GetImplementation())
                return names[i];
        throw std::runtime_error("Unknown Bullet contact body");
    }

    bool Swap(char a, char b) const {
        return b == 'm' || (a != 'm' && a != direct[0]);
    }

    bool OnReportContact(const V& p, const V& q, const ChMatrix33<>& plane, double gap, double,
                         const V&, const V&, ChContactable* A, ChContactable* B, int) override {
        const auto a = Name(A);
        const auto b = Name(B);
        const bool swap = Swap(a, b);
        const std::string pair = swap ? std::string{b, a} : std::string{a, b};
        const V n = plane.GetAxisX();
        hits.push_back({pair, swap ? q : p, swap ? p : q, swap ? -n : n, gap});
        return true;
    }
};

void xyz(const V& p) {
    std::cout << ',' << p.x() << ',' << p.y() << ',' << p.z();
}

// Check report order independently against the global Bullet dispatcher.
std::vector<int> Identify(const ChSystemNSC& sys, const Report& report, size_t call, const std::string& order, Scenario scenario) {
    const auto bullet = std::static_pointer_cast<ChCollisionSystemBullet>(sys.GetCollisionSystem());
    auto dispatcher = bullet->GetBulletCollisionWorld()->getDispatcher();
    std::vector<int> children;
    int direct = 0;
    for (int slot = 0; slot < dispatcher->getNumManifolds(); ++slot) {
        const auto* manifold = dispatcher->getManifoldByIndexInternal(slot);
        const auto a = report.Name(manifold->getBody0());
        const auto b = report.Name(manifold->getBody1());
        const bool mesh = a == 'm';
        const bool swap = report.Swap(a, b);
        if (!mesh) {
            ++direct;
            // After the first impact the dispatcher keeps the direct slot,
            // including both separated poses with no remaining points.
            const std::array<int, 11> counts{0, 1, 1, 1, 1, 0, 1, 2, 2, 0, 1};
            if (order.find(a) >= order.find(b) || (scenario == Scenario::Direct && manifold->getNumContacts() != counts[call]) ||
                manifold->getContactBreakingThreshold() != 0.3f / 128)
                throw std::runtime_error("Unexpected direct contact manifold");
        }
        const std::string pair = mesh ? std::string{a, b} : report.direct;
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
    if (scenario == Scenario::Direct && direct != (call ? 1 : 0))
        throw std::runtime_error("Unexpected direct manifold lifetime");
    return children;
}

void Run(const std::string& order, Scenario scenario, bool rotated, bool anchors) {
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

    const bool alike = scenario == Scenario::Boxes || scenario == Scenario::Cylinders;
    auto first = std::make_shared<ChBody>();
    auto second = std::make_shared<ChBody>();
    if (scenario == Scenario::Cylinders)
        first->AddCollisionShape(std::make_shared<ChCollisionShapeCylinder>(material, 0.25, 0.375));
    else
        first->AddCollisionShape(std::make_shared<ChCollisionShapeBox>(material, V(0.5, 0.25, 0.375)));
    if (scenario == Scenario::Boxes)
        second->AddCollisionShape(std::make_shared<ChCollisionShapeBox>(material, V(0.375, 0.375, 0.5)));
    else
        second->AddCollisionShape(std::make_shared<ChCollisionShapeCylinder>(material, 0.1875, 0.5));
    if (rotated)
        second->SetRot(scenario == Scenario::Boxes ? QuatFromAngleZ(0.125) : QuatFromAngleY(0.125));
    for (const auto& body : {first, second}) {
        body->SetMass(2.);
        body->SetInertiaXX({1, 1, 1});
        body->GetCollisionModel()->SetSafeMargin(1. / 128.);
        body->GetCollisionModel()->SetEnvelope(0);
        body->EnableCollision(true);
    }
    auto add_anchor = [&]() {
        if (anchors) {
            auto anchor = std::make_shared<ChBody>();
            anchor->SetFixed(true);
            sys.AddBody(anchor);
        }
    };
    add_anchor();
    for (char id : order) {
        sys.AddBody(id == 'm' ? floor : (id == (alike ? 'a' : 'b') ? first : second));
        add_anchor();
    }

    // Begin apart. Overlap the +X side by 1/256 m before rotation, hold
    // and slide, then separate. Approach the opposite side and test a
    // deep central overlap.
    struct Pose {
        double first_x, second_x, second_y;
    };
    const Pose side{0.25, 0.68359375, 0.5};
    const Pose separated{0.25, 0.75, 0.5};
    const Pose center{0.5, 0.5, 0.5};
    std::vector<Pose> poses{separated, side, side, Pose{side.first_x, side.second_x, 0.53125},
                            Pose{side.first_x, side.second_x, 0.5625}, separated, Pose{0.75, 0.31640625, 0.5},
                            center, center, Pose{0.75, 0.25, 0.5}, center};
    std::vector<unsigned int> counts{7, 9, 9, 9, 9, 7, 9, 10, 10, 7, 9};
    if (scenario == Scenario::Jump) {
        // Teleport through the box. When the mesh was inserted last,
        // broadphase cleanup reaches the separated pair immediately.
        const Pose far{0.5, 4., 0.5};
        poses = {Pose{0.75, 0.31640625, 0.5}, center, far, far, center};
        const unsigned int retained = order.back() != 'm';
        counts = {9, 10, 4 + retained, 4 + retained, 9 + retained};
    } else if (scenario == Scenario::Boxes) {
        // During the slide, the box-box manifold holds three or four
        // points depending on which box was inserted first.
        if (rotated) {
            counts = {7, 10, 10, 10, 10, 7, 10, 11, 12, 7, 12};
        } else {
            const unsigned int slide = order.find('a') < order.find('b') ? 12 : 11;
            counts = {7, 12, 12, slide, slide, 7, 12, 12, 12, 7, 12};
        }
    } else if (scenario == Scenario::Cylinders && rotated) {
        counts = {5, 8, 8, 8, 7, 5, 9, 9, 9, 7, 9};
    }
    V side_normal;
    Hit deep{};
    for (size_t call = 0; call < poses.size(); ++call) {
        const auto [first_x, second_x, second_y] = poses[call];
        first->SetPos({first_x, 0.5, 0.1875 + 1. / 32. - 1. / 512.});
        second->SetPos({second_x, second_y, 0.25 + 1. / 32. - 1. / 512.});
        const auto count = sys.ComputeCollisions();
        auto report = std::make_shared<Report>(floor.get(), first.get(), second.get(), order, alike);
        sys.GetContactContainer()->ReportAllContacts(report);
        const auto children = Identify(sys, *report, call, order, scenario);
        if (count != counts[call] || count != children.size() || count != report->hits.size())
            throw std::runtime_error("Inconsistent contact count");

        for (size_t i = 0; i < count; ++i) {
            const auto& hit = report->hits[i];
            // In deep overlap the side witness precedes a new point along
            // -Y. Reentering from separation leaves only the new point.
            if (scenario == Scenario::Direct && hit.pair == "cb") {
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
            std::cout << order << ',';
            if (alike)
                std::cout << rotated << ',';
            std::cout << call << ',' << first_x << ',' << second_x << ',' << second_y << ',' << count << ','
                      << i << ',' << hit.pair << ',' << children[i] << ',' << hit.gap;
            xyz(hit.a);
            xyz(hit.b);
            xyz(hit.normal);
            std::cout << '\n';
        }
    }
}

int main(int argc, char** argv) {
    const std::string mode = argc > 1 ? argv[1] : "";
    std::cout << std::setprecision(17);
    if (mode == "--boxes" || mode == "--cylinders") {
        std::cout << "order,rotated,call,firstX,secondX,secondY,count,ordinal,pair,child,gap,"
                  << "ax,ay,az,bx,by,bz,nx,ny,nz\n";
        for (auto order : {"mab", "mba", "amb", "bma", "abm", "bam"})
            for (bool rotated : {false, true})
                Run(order, mode == "--boxes" ? Scenario::Boxes : Scenario::Cylinders, rotated, argc > 2);
    } else {
        std::cout << "order,call,boxX,cylinderX,cylinderY,count,ordinal,pair,child,gap,"
                  << "ax,ay,az,bx,by,bz,nx,ny,nz\n";
        for (auto order : {"mbc", "mcb", "bmc", "cmb", "bcm", "cbm"})
            Run(order, mode == "--jump" ? Scenario::Jump : Scenario::Direct, false, argc > 2);
    }
}
CPP

"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -I"$root/src/chrono/collision/bullet" -isystem "$eigen" \
    "$out/mesh-mixed-direct.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/mesh-mixed-direct"
"$out/mesh-mixed-direct" > "$out/direct.csv"
"$out/mesh-mixed-direct" --jump > "$out/jump.csv"
"$out/mesh-mixed-direct" --boxes > "$out/boxes.csv"
"$out/mesh-mixed-direct" --cylinders > "$out/cylinders.csv"

for mode in direct jump boxes cylinders; do
    "$out/mesh-mixed-direct" "--$mode" --anchors > "$out/$mode-anchors.csv"
    cmp "$out/$mode.csv" "$out/$mode-anchors.csv"
done
