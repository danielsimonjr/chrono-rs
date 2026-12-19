#!/usr/bin/env bash
# Read the original Bullet pair cache before any solver can reorder contacts.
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
#include "chrono/collision/ChCollisionShapeTriangleMesh.h"
#include "chrono/collision/bullet/ChCollisionSystemBullet.h"
#include "chrono/geometry/ChTriangleMeshConnected.h"
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChContactMaterialNSC.h"
#include "chrono/physics/ChSystemNSC.h"
#include <iostream>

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

struct MeshScene {
    ChSystemNSC sys;
    std::shared_ptr<ChContactMaterialNSC> material = std::make_shared<ChContactMaterialNSC>();

    MeshScene() { sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET); }

    std::shared_ptr<ChBody> add(bool fixed) {
        auto body = std::make_shared<ChBody>();
        auto mesh = std::make_shared<ChTriangleMeshConnected>();
        mesh->AddTriangle({0, 0, 0}, {1, 0, 0}, {0, 1, 0});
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

int main() {
    probe(false);
    probe(true);
    teleport(false);
    teleport(true);
    appendToScene(2, false, "two-movers", "third-mover");
    appendToScene(2, true, "two-fixed", "two-fixed-plus-mover");
    appendToScene(3, true, "three-fixed", "three-fixed-plus-mover");
    releaseFixed();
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
EXPECTED
