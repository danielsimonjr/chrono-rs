#!/usr/bin/env bash
# Linux, C++17 and a configured Chrono build (the header is header-only).
#   bash collision-pair.sh /path/to/chrono-build /path/to/output
#
# ChCollisionPair (src/chrono/collision/ChCollisionPair.h): the default and
# intersection constructors, Set through the full constructor (float normal,
# distance from Vdot, which returns a float), SwapGeometries and the four
# reaction-cache calls, with and without a cache. One row per case:
# case, geo1, geo2 (-1 for none), p1 xyz, p2 xyz, normal xyz, norm_dist,
# just_intersection, has cache, then after SwapGeometries p1 xyz, p2 xyz,
# normal xyz, norm_dist, then the speed and position fetches (outputs
# preset to -7 when the cache is absent), then the six cache values after
# storing speed (10, 20, 30) and position (40, 50, 60).
set -euo pipefail
build=$(realpath "${1:?Provide a configured Chrono build directory}")
mkdir -p "${2:?Provide a scratch output directory}"
out=$(realpath "$2")
cache=$build/CMakeCache.txt
setting() { sed -n "s/^$1:[^=]*=//p" "$cache"; }
root=$(setting CMAKE_HOME_DIRECTORY)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
compiler=$(setting CMAKE_CXX_COMPILER)
cat > "$out/collision-pair.cpp" <<'CPP'
#include "chrono/collision/ChCollisionPair.h"
#include "chrono/geometry/ChSphere.h"
#include <iomanip>
#include <iostream>
using namespace chrono;
ChSphere g1, g2;
int id(ChGeometry* g) { return g == &g1 ? 0 : g == &g2 ? 1 : -1; }
void row(int k, ChCollisionPair& p, bool cached) {
    auto v = [](const auto& a) { std::cout << ',' << a.x() << ',' << a.y() << ',' << a.z(); };
    std::cout << k << ',' << id(p.geo1) << ',' << id(p.geo2);
    v(p.p1); v(p.p2); v(p.normal);
    std::cout << ',' << p.norm_dist << ',' << p.just_intersection << ',' << cached;
    p.SwapGeometries();
    v(p.p1); v(p.p2); v(p.normal);
    std::cout << ',' << p.norm_dist;
    float n = -7, u = -7, w = -7;
    p.CacheFetchSpeedSolutionFromManifold(n, u, w);
    std::cout << ',' << n << ',' << u << ',' << w;
    n = u = w = -7;
    p.CacheFetchPositionSolutionFromManifold(n, u, w);
    std::cout << ',' << n << ',' << u << ',' << w;
    p.CacheStoreSpeedSolutionIntoManifold(10, 20, 30);
    p.CacheStorePositionSolutionIntoManifold(40, 50, 60);
    for (int i = 0; i < 6; ++i)
        std::cout << ',' << (cached ? p.reactions_cache[i] : 0.f);
    std::cout << '\n';
}
int main() {
    std::cout << std::setprecision(17);
    {
        ChCollisionPair p;
        row(0, p, false);
    }
    {
        ChCollisionPair p(&g1, &g2);
        p.reactions_cache = nullptr;  // the constructor leaves it uninitialized
        row(1, p, false);
    }
    struct Case { ChVector3d a, b; ChVector3f n; bool cached; };
    const Case cases[] = {
        {{0.1, 0.2, 0.3}, {0.1, 0.2, 0.3 + 1. / 3.}, {0, 0, 1}, false},
        {{1, -2, 0.5}, {0.25, 3, -1.75}, {0.6f, -0.8f, 0}, true},
        {{-1e3, 1e-3, 7}, {1e3, -1e-3, -7}, {0.267261f, 0.534522f, 0.801784f}, true},
        {{0, 0, 0}, {0, 0, -0.01}, {0, 0, 1}, true},
        {{2, 2, 2}, {2, 2, 2}, {0, 1, 0}, false},
        {{0.3, -0.7, 0.11}, {-0.3, 0.7, -0.11}, {-1, 0, 0}, true},
        // Finite points whose distance overflows the float that Vdot returns.
        {{0, 0, 0}, {1e39, 0, 0}, {1, 0, 0}, false},
        {{0, 0, 0}, {1e39, 0, 0}, {-1, 0, 0}, false},
    };
    int k = 2;
    for (const auto& c : cases) {
        float store[6] = {1.5f, -2.25f, 3.125f, 0.1f, -0.2f, 0.3f};
        ChCollisionPair p(k % 2 ? &g2 : &g1, k % 3 ? &g1 : nullptr, c.a, c.b, c.n, c.cached ? store : nullptr);
        row(k++, p, c.cached);
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O2 -DNDEBUG -I"$root/src" -I"$build" -isystem "$eigen" \
    -isystem "$root/src/chrono_thirdparty/yaml-cpp/include" \
    "$out/collision-pair.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/collision-pair"
"$out/collision-pair" > "$out/collision-pair.csv"
