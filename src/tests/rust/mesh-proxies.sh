#!/usr/bin/env bash
# Read the original Bullet pair cache before any solver can reorder contacts.
# Usage: bash src/tests/rust/mesh-proxies.sh BUILD OUT
set -euo pipefail
build=$(realpath "${1:?Provide a shared Chrono_core build directory}")
mkdir -p "${2:?Provide a scratch output directory}"
out=$(realpath "$2")
root=$(git rev-parse --show-toplevel)
cat > "$out/mesh-proxies.cpp" <<'CPP'
#include "BulletCollision/BroadphaseCollision/cbtDbvtBroadphase.h"
#include <iostream>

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
    auto& pairs = tree.getOverlappingPairCache()->getOverlappingPairArray();
    std::cout << (reposition ? "reposition" : "initial");
    for (int i = 0; i < pairs.size(); ++i)
        std::cout << " " << pairs[i].m_pProxy0->getUid() - 1 << "," << pairs[i].m_pProxy1->getUid() - 1;
    std::cout << "\n";
    for (auto leaf : leaves)
        tree.destroyProxy(leaf, nullptr);
}

int main() {
    probe(false);
    probe(true);
}
CPP
"${CXX:-c++}" -std=c++17 -DNDEBUG -I"$root/src" -I"$build" -I"$root/src/chrono/collision/bullet" \
    "$out/mesh-proxies.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/mesh-proxies"
"$out/mesh-proxies" | tee "$out/pairs.txt"
diff -u - "$out/pairs.txt" <<'EXPECTED'
initial 0,1 1,2 0,2
reposition 0,2 1,2
EXPECTED
