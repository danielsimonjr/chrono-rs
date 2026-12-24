#!/usr/bin/env bash
# Usage: bash src/tests/rust/sensor-kdtree.sh BUILD OUT
# Compile the actual Kdtree.cpp of chrono_sensor/utils (plain C++, no back-end) and query it. The data pointer of a
# point is its insertion index plus one. Headerless rows of OUT/cpp.csv, floats with 9 significant digits:
#   1,tree,index,x,y,z                    a point of tree 0 (grid and pseudo-random points) or 1 (sorted chain)
#   2,tree,xmin,ymin,zmin,xmax,ymax,zmax  the bounding box (tree->rect) after the inserts
#   3,tree,x,y,z,range,size,indices...    kd_nearest_range, walking the result list with kd_res_next
#   4,tree,x,y,z,index                    kd_nearest (index -1 for no result)
#   5,step,size,index                     after kd_clear: an empty range result and no nearest point, then one
#                                         point inserted again: its range result and nearest point
#   6,data,x,y,z                          kd_res_item at the cursor after kd_res_rewind of a range result
set -euo pipefail
build=$(realpath "${1:?Provide Chrono build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
cat > "$out/kdtree.cpp" <<'CPP'
#include <cstdint>
#include <cstdio>
#include <vector>
#include "chrono_sensor/utils/Kdtree.h"
static unsigned state = 12345u;
static float uniform() {  // 24-bit fractions, exact in float
    state = state * 1664525u + 1013904223u;
    return float(state >> 8) / 16777216.f;
}
static int index_of(void* data) { return int(reinterpret_cast<intptr_t>(data)) - 1; }
static void range(int t, kdtree* kd, float x, float y, float z, float r) {
    float pos[3] = {x, y, z};
    kdres* set = kd_nearest_range(kd, pos, r);
    std::printf("3,%d,%.9g,%.9g,%.9g,%.9g,%d", t, x, y, z, r, kd_res_size(set));
    for (kd_res_rewind(set); !kd_res_end(set); kd_res_next(set))
        std::printf(",%d", index_of(kd_res_item(set, nullptr)));
    std::printf("\n");
    kd_res_free(set);
}
static void nearest(int t, kdtree* kd, float x, float y, float z) {
    float pos[3] = {x, y, z};
    kdres* set = kd_nearest(kd, pos);
    std::printf("4,%d,%.9g,%.9g,%.9g,%d\n", t, x, y, z, set ? index_of(kd_res_item(set, nullptr)) : -1);
    if (set)
        kd_res_free(set);
}
int main() {
    // Tree 0: a grid of quarter metres with repeated points, then pseudo-random points.
    std::vector<std::vector<float>> pts;
    for (int i = 0; i < 4; i++)
        for (int j = 0; j < 3; j++)
            for (int k = 0; k < 2; k++)
                pts.push_back({0.25f * i, 0.25f * j, 0.25f * k});
    pts.push_back({0.25f, 0.25f, 0.f});
    pts.push_back({0.5f, 0.f, 0.25f});
    for (int i = 0; i < 40; i++)
        pts.push_back({2 * uniform() - 1, 2 * uniform() - 1, uniform()});
    // Tree 1: a sorted chain, the deep case of the recursion.
    std::vector<std::vector<float>> chain;
    for (int i = 0; i < 30; i++)
        chain.push_back({0.125f * i, 0.0625f * i, 0.f});
    std::vector<std::vector<std::vector<float>>> sets = {pts, chain};
    for (int t = 0; t < 2; t++) {
        kdtree* kd = kd_create();
        for (size_t i = 0; i < sets[t].size(); i++) {
            const auto& p = sets[t][i];
            std::printf("1,%d,%zu,%.9g,%.9g,%.9g\n", t, i, p[0], p[1], p[2]);
            kd_insert(kd, p.data(), reinterpret_cast<void*>(intptr_t(i + 1)));
        }
        std::printf("2,%d,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g\n", t, kd->rect->min[0], kd->rect->min[1], kd->rect->min[2],
                    kd->rect->max[0], kd->rect->max[1], kd->rect->max[2]);
        // Ranges on the grid hit points at exactly the range, some behind a splitting plane.
        const float radii[] = {0.f, 0.1f, 0.25f, 0.3f, 0.5f, 0.75f, 2.f};
        const float centres[][3] = {{0.25f, 0.25f, 0.f}, {0.5f, 0.25f, 0.25f}, {0.f, 0.f, 0.f}, {0.375f, 0.125f, 0.125f},
                                    {-0.3f, 0.6f, 0.4f}, {1.f, 1.f, 1.f}, {2.f, 0.5f, 0.f}};
        for (const auto& c : centres)
            for (float r : radii)
                range(t, kd, c[0], c[1], c[2], r);
        for (int q = 0; q < 30; q++) {
            float x = 2.5f * uniform() - 1, y = 2 * uniform() - 1, z = 1.5f * uniform() - 0.25f;
            range(t, kd, x, y, z, 0.4f * uniform());
            nearest(t, kd, x, y, z);
        }
        for (const auto& c : centres)
            nearest(t, kd, c[0], c[1], c[2]);
        // Points halfway between grid points: ties, which the first point found keeps.
        for (int i = 0; i < 7; i++)
            for (int j = 0; j < 5; j++)
                for (int k = 0; k < 3; k++)
                    nearest(t, kd, 0.125f * i, 0.125f * j, 0.125f * k);
        if (t == 0) {
            float origin[3] = {0.25f, 0.25f, 0.f};
            kdres* set = kd_nearest_range(kd, origin, 0.3f);
            kd_res_next(set);
            kd_res_rewind(set);
            float pos[3];
            int data = index_of(kd_res_item(set, pos));
            std::printf("6,%d,%.9g,%.9g,%.9g\n", data, pos[0], pos[1], pos[2]);
            kd_res_free(set);
            kd_clear(kd);
            kdres* empty = kd_nearest_range(kd, origin, 1.f);
            kdres* none = kd_nearest(kd, origin);
            std::printf("5,0,%d,%d\n", kd_res_size(empty), none ? 0 : -1);
            kd_res_free(empty);
            float p[3] = {1.f, 2.f, 3.f};
            kd_insert(kd, p, reinterpret_cast<void*>(intptr_t(8)));
            kdres* one = kd_nearest_range(kd, p, 0.f);
            kdres* near = kd_nearest(kd, origin);
            std::printf("5,1,%d,%d\n", kd_res_size(one), index_of(kd_res_item(near, nullptr)));
            kd_res_free(one);
            kd_res_free(near);
        }
        kd_free(kd);
    }
}
CPP
"$compiler" -std=c++17 -O2 -ffp-contract=off -I"$root/src" "$out/kdtree.cpp" "$root/src/chrono_sensor/utils/Kdtree.cpp" \
    -o "$out/kdtree"
"$out/kdtree" > "$out/cpp.csv"
