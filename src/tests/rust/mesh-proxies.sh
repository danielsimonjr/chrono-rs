#!/usr/bin/env bash
# Read the original Bullet pair cache before any solver can reorder contacts.
# The squares probe prints dispatcher slots as bodyIDs/faceIDs:pointCount
# and, for the mask change, the shared world (x,y) of each witness pair.
# The mask probe prints mover contacts as supportID:pointCount.
# Usage: bash src/tests/rust/mesh-proxies.sh BUILD OUT
set -euo pipefail
build=$(realpath "${1:?Provide a shared Chrono_core build directory}")
mkdir -p "${2:?Provide a scratch output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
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
cat > "$out/mesh-proxies.cpp" <<'CPP'
#include "BulletCollision/BroadphaseCollision/cbtDbvtBroadphase.h"
#include "BulletCollision/CollisionDispatch/cbtCompoundCompoundCollisionAlgorithm.h"
#include "chrono/collision/ChCollisionShapeTriangleMesh.h"
#include "chrono/collision/bullet/ChCollisionSystemBullet.h"
#include "chrono/geometry/ChTriangleMeshConnected.h"
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChContactMaterialNSC.h"
#include "chrono/physics/ChSystemNSC.h"
#include <iostream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

void report(cbtBroadphaseInterface& tree, const char* label) {
    auto& pairs = tree.getOverlappingPairCache()->getOverlappingPairArray();
    std::cout << label;
    for (int i = 0; i < pairs.size(); ++i)
        std::cout << " " << pairs[i].m_pProxy0->getUid() - 1 << "," << pairs[i].m_pProxy1->getUid() - 1;
    std::cout << "\n";
}

void probe(bool reposition) {
    cbtDbvtBroadphase tree;
    cbtBroadphaseProxy* leaves[3];
    const float radius = 1.f / 32;
    const float heights[] = {0, reposition ? 3.f / 32 : 1.f / 64, reposition ? 2.f : 2.f / 64};
    for (int i = 0; i < 3; ++i) {
        float z = heights[i];
        leaves[i] = tree.createProxy({-radius, -radius, z - radius}, {1 + radius, 1 + radius, z + radius},
                                     0, nullptr, 1, 1, nullptr);
    }
    tree.calculateOverlappingPairs(nullptr);
    if (reposition) {
        const float z = 3.f / 64;
        tree.setAabb(leaves[2], {-radius, -radius, z - radius}, {1 + radius, 1 + radius, z + radius}, nullptr);
        tree.calculateOverlappingPairs(nullptr);
    }
    report(tree, reposition ? "reposition" : "initial");
    for (auto leaf : leaves)
        tree.destroyProxy(leaf, nullptr);
}

using namespace chrono;

enum class Surface { Triangle, Square, Fan };

struct MeshScene {
    ChSystemNSC sys;
    std::shared_ptr<ChContactMaterialNSC> material = std::make_shared<ChContactMaterialNSC>();

    MeshScene() { sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET); }

    std::shared_ptr<ChBody> add(bool fixed, Surface surface = Surface::Triangle) {
        auto body = std::make_shared<ChBody>();
        auto mesh = std::make_shared<ChTriangleMeshConnected>();
        if (surface != Surface::Triangle) {
            mesh->GetCoordsVertices() = {{0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {1, 1, 0}};
            if (surface == Surface::Fan) {
                mesh->GetCoordsVertices().push_back({0.5, 0.5, 0});
                mesh->GetIndicesVertices() = {{0, 1, 4}, {1, 3, 4}, {3, 2, 4}, {2, 0, 4}};
            } else {
                mesh->GetIndicesVertices() = {{0, 1, 2}, {1, 3, 2}};
            }
        } else {
            mesh->AddTriangle({0, 0, 0}, {1, 0, 0}, {0, 1, 0});
        }
        body->SetFixed(fixed);
        body->AddCollisionShape(std::make_shared<ChCollisionShapeTriangleMesh>(material, mesh, fixed, false, 1. / 32));
        body->GetCollisionModel()->SetEnvelope(0);
        body->EnableCollision(true);
        sys.AddBody(body);
        return body;
    }

    void appendMover() {
        // Bind the new proxy explicitly after the initial collision query.
        sys.GetCollisionSystem()->BindItem(add(false));
    }

    void sample(const char* label) {
        sys.ComputeCollisions();
        auto bullet = std::static_pointer_cast<ChCollisionSystemBullet>(sys.GetCollisionSystem());
        report(*bullet->GetBulletCollisionWorld()->getBroadphase(), label);
    }
};

// Keep the same world across queries. The raw cache includes fixed pair
// (1,2), and incremental cleanup retains (0,2) during the separated step.
void teleport(bool append) {
    MeshScene scene;
    auto mover = scene.add(false);
    scene.add(true);
    scene.add(true);
    scene.sample(append ? "before-append" : "coincident");
    if (append) {
        scene.appendMover();
        scene.sample("appended");
    }
    mover->SetPos({0, 0, 2});
    scene.sample(append ? "appended-away" : "away");
    mover->SetPos({0, 0, 0});
    scene.sample(append ? "appended-returned" : "returned");
}

void appendToScene(int count, bool fixed, const char* before, const char* after) {
    MeshScene scene;
    for (int i = 0; i < count; ++i)
        scene.add(fixed);
    scene.sample(before);
    scene.appendMover();
    scene.sample(after);
}

void releaseFixed() {
    MeshScene scene;
    auto first = scene.add(true);
    auto middle = scene.add(true);
    auto last = scene.add(true);
    scene.sample("before-release");
    // SetFixed changes solver participation without rebinding the proxy.
    last->SetFixed(false);
    scene.sample("released-2");
    first->SetFixed(false);
    scene.sample("released-2-0");
    middle->SetFixed(false);
    scene.sample("released-all");
}

void maskProbe(bool masked) {
    MeshScene scene;
    // Insert a silent proxy at the second support's position. It still
    // shapes the tree, reversing which support the mover encounters first.
    if (masked) {
        auto extra = scene.add(true);
        extra->SetPos({1. / 8, 0, 0});
        extra->GetCollisionModel()->SetFamilyMask(0);
    }
    scene.add(true);
    scene.add(true)->SetPos({1. / 8, 0, 0});
    scene.add(false)->SetPos({1. / 16, 0, 1. / 64});
    scene.sample(masked ? "with-masked" : "without-masked");
    auto bullet = std::static_pointer_cast<ChCollisionSystemBullet>(scene.sys.GetCollisionSystem());
    auto world = bullet->GetBulletCollisionWorld();
    if (masked) {
        auto& objects = world->getCollisionObjectArray();
        if (objects.size() != 4 || !objects[0]->getBroadphaseHandle() ||
            objects[0]->getBroadphaseHandle()->m_collisionFilterMask != 0)
            throw std::runtime_error("Expected a bound zero-mask proxy");
    }
    auto dispatcher = world->getDispatcher();
    const int mover = masked ? 3 : 2;
    std::cout << (masked ? "masked-hits" : "baseline-hits");
    for (int i = 0; i < dispatcher->getNumManifolds(); ++i) {
        auto m = dispatcher->getManifoldByIndexInternal(i);
        const int a = m->getBody0()->getWorldArrayIndex(), b = m->getBody1()->getWorldArrayIndex();
        if (a == mover || b == mover)
            std::cout << " " << (a == mover ? b : a) << ":" << m->getNumContacts();
    }
    std::cout << "\n";
}

enum class MaskEdit { SeparatePasses, FirstThenSecond, SecondThenFirst, Toggle };

void changeMask(MaskEdit edit, const char* result) {
    MeshScene scene;
    auto first = scene.add(true)->GetCollisionModel();
    auto second = scene.add(true)->GetCollisionModel();
    auto mover = scene.add(false);
    mover->SetPos({0, 0, 1. / 16});
    const short original = second->GetFamilyMask();
    scene.sys.ComputeCollisions();
    auto bullet = std::static_pointer_cast<ChCollisionSystemBullet>(scene.sys.GetCollisionSystem());
    auto world = bullet->GetBulletCollisionWorld();
    // Changing a bound mask removes and reinserts the Bullet object. Its
    // proxy UID and array index can change, so keep the original object IDs.
    auto& objects = world->getCollisionObjectArray();
    const cbtCollisionObject* initial[] = {objects.at(0), objects.at(1), objects.at(2)};
    auto id = [&](const void* object) {
        for (int i = 0; i < 3; ++i)
            if (object == initial[i])
                return i;
        throw std::runtime_error("Unrecognized mask probe body");
    };
    auto reportState = [&](const char* label) {
        auto& pairs = world->getBroadphase()->getOverlappingPairCache()->getOverlappingPairArray();
        std::cout << label;
        for (int i = 0; i < pairs.size(); ++i)
            std::cout << " " << id(pairs[i].m_pProxy0->m_clientObject) << ","
                      << id(pairs[i].m_pProxy1->m_clientObject);
        std::cout << " hits";
        auto dispatcher = world->getDispatcher();
        for (int i = 0; i < dispatcher->getNumManifolds(); ++i) {
            auto m = dispatcher->getManifoldByIndexInternal(i);
            const int a = id(m->getBody0()), b = id(m->getBody1());
            if (a == 2 || b == 2)
                std::cout << " " << (a == 2 ? b : a) << ":" << m->getNumContacts();
        }
        std::cout << " NSC " << scene.sys.GetNumContacts() << "\n";
    };
    // Mask 1 still admits family 0. Only the order of the two edits changes.
    switch (edit) {
        case MaskEdit::SeparatePasses:
            reportState("mask-start");
            second->SetFamilyMask(0);
            scene.sys.ComputeCollisions();
            reportState("mask-off");
            second->SetFamilyMask(original);
            scene.sys.ComputeCollisions();
            reportState("mask-on");
            break;
        case MaskEdit::FirstThenSecond:
            first->SetFamilyMask(1);
            second->SetFamilyMask(1);
            break;
        case MaskEdit::SecondThenFirst:
            second->SetFamilyMask(1);
            first->SetFamilyMask(1);
            break;
        case MaskEdit::Toggle:
            second->SetFamilyMask(0);
            second->SetFamilyMask(original);
            break;
    }
    mover->SetPos({0, 0, 3. / 64});
    scene.sys.ComputeCollisions();
    reportState(result);
}

void releaseSquares(bool rebind, Surface lower = Surface::Square, Surface upper = Surface::Square) {
    MeshScene scene;
    auto first = scene.add(true, lower);
    auto middle = scene.add(true, upper);
    auto last = rebind ? nullptr : scene.add(true, Surface::Square);
    middle->SetPos({0, 0, 1. / 64});
    if (last)
        last->SetPos({0, 0, 2. / 64});
    auto bullet = std::static_pointer_cast<ChCollisionSystemBullet>(scene.sys.GetCollisionSystem());
    auto world = bullet->GetBulletCollisionWorld();
    std::vector<const cbtCollisionObject*> initial;
    auto id = [&](const cbtCollisionObject* body) {
        for (size_t i = 0; i < initial.size(); ++i)
            if (initial[i] == body)
                return i;
        throw std::runtime_error("Unrecognized square");
    };
    // All child AABBs overlap. The first pass allocates one manifold per
    // visit, including empty slots which have no point to identify a face.
    static std::vector<std::pair<const cbtCollisionShape*, const cbtCollisionShape*>> visits;
    std::vector<const cbtPersistentManifold*> slots;
    auto face = [](const cbtCollisionObject* body, const cbtCollisionShape* child) {
        if (!body->getCollisionShape()->isCompound())
            throw std::runtime_error("Expected a compound mesh");
        auto mesh = static_cast<const cbtCompoundShape*>(body->getCollisionShape());
        for (int i = 0; i < mesh->getNumChildShapes(); ++i)
            if (mesh->getChildShape(i) == child)
                return i;
        throw std::runtime_error("Unknown child shape");
    };
    auto sample = [&](const std::string& label, bool allocate = false) {
        auto previous = gCompoundCompoundChildShapePairCallback;
        if (allocate) {
            visits.clear();
            slots.clear();
            gCompoundCompoundChildShapePairCallback = [](const cbtCollisionShape* a, const cbtCollisionShape* b) {
                visits.emplace_back(a, b);
                return true;
            };
        }
        scene.sys.ComputeCollisions();
        gCompoundCompoundChildShapePairCallback = previous;
        if (initial.empty())
            for (int i = 0; i < world->getNumCollisionObjects(); ++i)
                initial.push_back(world->getCollisionObjectArray().at(i));
        auto dispatcher = world->getDispatcher();
        if (dispatcher->getNumManifolds() != int(visits.size()))
            throw std::runtime_error("Unexpected manifold count");
        std::cout << label;
        for (int i = 0; i < dispatcher->getNumManifolds(); ++i) {
            auto m = dispatcher->getManifoldByIndexInternal(i);
            if (i == int(slots.size()))
                slots.push_back(m);
            if (slots[i] != m)
                throw std::runtime_error("Dispatcher slot changed during release");
            const int a = face(m->getBody0(), visits[i].first);
            const int b = face(m->getBody1(), visits[i].second);
            std::cout << " " << id(m->getBody0()) << id(m->getBody1()) << "/" << a << b
                      << ":" << m->getNumContacts();
            for (int j = 0; j < m->getNumContacts(); ++j) {
                const auto& pt = m->getContactPoint(j);
                if (pt.m_index0 != a || pt.m_index1 != b)
                    throw std::runtime_error("Point belongs to a different triangle pair");
                if (rebind) {
                    const auto& p = pt.getPositionWorldOnA();
                    const auto& q = pt.getPositionWorldOnB();
                    if (p.x() != q.x() || p.y() != q.y())
                        throw std::runtime_error("Expected vertically aligned witnesses");
                    std::cout << "(" << p.x() << "," << p.y() << ")";
                }
            }
        }
        if (rebind)
            std::cout << " NSC " << scene.sys.GetNumContacts();
        std::cout << "\n";
    };
    if (rebind) {
        const std::string label = lower == Surface::Fan ? "fan-square" :
                                  upper == Surface::Fan ? "square-fan" : "squares";
        sample(label + "-before-mask", true);
        first->GetCollisionModel()->SetFamilyMask(1);
        sample(label + "-after-mask", true);
        middle->SetFixed(false);
        sample(label + "-after-release");
        return;
    }
    sample("squares-fixed", true);
    last->SetFixed(false);
    sample("squares-released-2");
    first->SetFixed(false);
    sample("squares-released-2-0");
    middle->SetFixed(false);
    sample("squares-released-all");
}

int main() {
    probe(false);
    probe(true);
    teleport(false);
    teleport(true);
    appendToScene(2, false, "two-movers", "third-mover");
    appendToScene(2, true, "two-fixed", "two-fixed-plus-mover");
    appendToScene(3, true, "three-fixed", "three-fixed-plus-mover");
    releaseFixed();
    maskProbe(false);
    maskProbe(true);
    changeMask(MaskEdit::SeparatePasses, "mask-penetrating");
    changeMask(MaskEdit::FirstThenSecond, "mask-edit-01");
    changeMask(MaskEdit::SecondThenFirst, "mask-edit-10");
    changeMask(MaskEdit::Toggle, "mask-toggle");
    releaseSquares(false);
    releaseSquares(true);
    releaseSquares(true, Surface::Square, Surface::Fan);
    releaseSquares(true, Surface::Fan, Surface::Square);
}
CPP
"${CXX:-$compiler}" -std=c++17 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -isystem "$eigen" \
    -I"$root/src" -I"$build" -I"$root/src/chrono/collision/bullet" \
    "$out/mesh-proxies.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/mesh-proxies"
"$out/mesh-proxies" | tee "$out/pairs.txt"
diff -u - "$out/pairs.txt" <<'EXPECTED'
initial 0,1 1,2 0,2
reposition 0,2 1,2
coincident 0,1 1,2 0,2
away 0,2 1,2
returned 0,2 1,2 0,1
before-append 0,1 1,2 0,2
appended 0,1 1,2 0,2 0,3 2,3 1,3
appended-away 1,3 1,2 0,2 0,3 2,3
appended-returned 1,3 1,2 0,2 0,3 2,3 0,1
two-movers 0,1
third-mover 0,1 0,2 1,2
two-fixed 0,1
two-fixed-plus-mover 0,1 0,2 1,2
three-fixed 0,1 1,2 0,2
three-fixed-plus-mover 0,1 1,2 0,2 0,3 2,3 1,3
before-release 0,1 1,2 0,2
released-2 0,1 1,2 0,2
released-2-0 0,1 1,2 0,2
released-all 0,1 1,2 0,2
without-masked 0,1 1,2 0,2
baseline-hits 1:1 0:1
with-masked 1,2 1,3 2,3
masked-hits 1:1 2:1
mask-start 0,1 1,2 0,2 hits 1:0 0:0 NSC 0
mask-off 0,2 hits 0:0 NSC 0
mask-on 0,2 2,1 0,1 hits 0:0 1:0 NSC 0
mask-penetrating 0,2 2,1 0,1 hits 0:3 1:3 NSC 6
mask-edit-01 2,0 2,1 0,1 hits 0:3 1:3 NSC 6
mask-edit-10 2,1 2,0 1,0 hits 1:3 0:3 NSC 6
mask-toggle 0,2 2,1 0,1 hits 0:3 1:3 NSC 6
squares-fixed 01/11:1 01/01:0 01/10:2 01/00:3 12/11:1 12/01:0 12/10:2 12/00:3 02/11:1 02/01:0 02/10:2 02/00:3
squares-released-2 01/11:1 01/01:0 01/10:2 01/00:3 12/11:1 12/01:0 12/10:2 12/00:3 02/11:1 02/01:0 02/10:2 02/00:3
squares-released-2-0 01/11:1 01/01:0 01/10:2 01/00:3 12/11:1 12/01:0 12/10:2 12/00:3 02/11:1 02/01:0 02/10:2 02/00:3
squares-released-all 01/11:1 01/01:0 01/10:2 01/00:3 12/11:1 12/01:0 12/10:2 12/00:3 02/11:1 02/01:0 02/10:2 02/00:3
squares-before-mask 01/11:1(1,1) 01/01:0 01/10:2(1,0)(0,1) 01/00:3(0,0)(1,0)(0,1) NSC 0
squares-after-mask 10/11:1(1,1) 10/01:2(1,0)(0,1) 10/10:0 10/00:3(0,0)(1,0)(0,1) NSC 0
squares-after-release 10/11:1(1,1) 10/01:2(1,0)(0,1) 10/10:0 10/00:3(0,0)(1,0)(0,1) NSC 6
square-fan-before-mask 01/13:0 01/12:1(0,1) 01/11:1(1,1) 01/03:0 01/02:1(0,1) 01/01:0 01/10:2(1,0)(0.5,0.5) 01/00:3(0,0)(1,0)(0.5,0.5) NSC 0
square-fan-after-mask 10/31:0 10/21:1(0,1) 10/11:1(1,1) 10/01:2(1,0)(0.5,0.5) 10/30:0 10/20:1(0,1) 10/10:0 10/00:3(0,0)(1,0)(0.5,0.5) NSC 0
square-fan-after-release 10/31:0 10/21:1(0,1) 10/11:1(1,1) 10/01:2(1,0)(0.5,0.5) 10/30:0 10/20:1(0,1) 10/10:0 10/00:3(0,0)(1,0)(0.5,0.5) NSC 8
fan-square-before-mask 01/31:0 01/21:1(1,1) 01/11:1(1,1) 01/01:0 01/30:2(0,0)(0,1) 01/20:1(0,1) 01/10:1(1,0) 01/00:2(0,0)(1,0) NSC 0
fan-square-after-mask 10/13:0 10/12:1(1,1) 10/11:1(1,1) 10/03:2(0,0)(0,1) 10/02:1(0,1) 10/01:1(1,0) 10/10:0 10/00:2(0,0)(1,0) NSC 0
fan-square-after-release 10/13:0 10/12:1(1,1) 10/11:1(1,1) 10/03:2(0,0)(0,1) 10/02:1(0,1) 10/01:1(1,0) 10/10:0 10/00:2(0,0)(1,0) NSC 8
EXPECTED
