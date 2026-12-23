#!/usr/bin/env bash
# Usage: bash src/tests/rust/fsi-sph-render.sh BUILD OUT
# The sprites of the Chrono::FSI SPH markers in a Chrono::Sensor scene: update_fsi_sph_sprite_instances of
# cuda/fsi_sph_render.cu compiled for the host on one thread, and EstimateFsiSphRenderCount of
# optix/ChOptixEngine.cpp. Real is float, as in the default SPH build. Headerless rows of OUT/cpp.csv:
#   0,case,markers,render count,templates,spacing,jitter (3),origin (3),scales (3 per template),(x,y,z)...
#   1,case,sprite,template,instance id,x,y,z,scale x,scale y,scale z     the translation and scale of the transform
#   2,markers,source spacing,render spacing,count                        the render count
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=${CXX:-$(setting CMAKE_CXX_COMPILER)}
sensor=$root/src/chrono_sensor
# The hash functions and the kernel, from the anonymous namespace.
sed -n '/^static __device__ unsigned int hash_u32/,/^}  \/\/ namespace$/p' "$sensor/cuda/fsi_sph_render.cu" | sed '$d' > "$out/kernel.inc"
grep -q 'update_fsi_sph_sprite_instances' "$out/kernel.inc"
sed -n '/^size_t EstimateFsiSphRenderCount/,/^}/p' "$sensor/optix/ChOptixEngine.cpp" > "$out/estimate.inc"
grep -q 'ratio \* ratio \* ratio' "$out/estimate.inc"
cat > "$out/sprites.cpp" <<'CPP'
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <limits>
#include <vector>
#define __device__
#define __global__
struct Dim { unsigned int x; };
static const Dim blockIdx{0}, threadIdx{0}, blockDim{1}, gridDim{1};
struct float3 { float x, y, z; };
typedef unsigned long long OptixTraversableHandle;
enum { OPTIX_INSTANCE_FLAG_DISABLE_ANYHIT = 1 };
struct OptixInstance {
    float transform[12];
    unsigned int instanceId, sbtOffset, visibilityMask, flags;
    OptixTraversableHandle traversableHandle;
};
namespace chrono { namespace fsi { namespace sph { typedef float Real; struct Real4 { Real x, y, z, w; }; } } }
namespace host {
#include "kernel.inc"
#include "estimate.inc"
}

struct Case {
    std::vector<float> markers;
    size_t count;
    std::vector<float3> scales;
    float spacing;
    float jitter[3], origin[3];
};

int main() {
    std::vector<float> grid;
    for (int i = 0; i < 4; i++)
        for (int j = 0; j < 3; j++)
            grid.insert(grid.end(), {0.02f * i - 0.5f, 0.02f * j + 0.25f, 1.125f + 0.01f * (i + j)});
    std::vector<Case> cases = {
        {grid, 12, {{1, 1, 1}}, 0.f, {0.005f, 0.005f, 0.f}, {0, 0, 0}},
        {grid, 12, {{0.5f, 0.5f, 0.5f}, {1, 2, 3}, {0.25f, 0.25f, 4}}, 0.02f, {0.005f, 0.005f, 0.f}, {1.5f, -2.f, 0.25f}},
        {grid, 96, {{1, 1, 1}, {2, 2, 2}}, 0.01f, {0.01f, 0.f, 0.003f}, {0, 0, 0}},
        {grid, 5, {{1, 1, 1}, {0.1f, 0.2f, 0.3f}}, 0.04f, {0.f, 0.f, 0.f}, {-1, 0, 0}},
        {grid, 37, {{1, 1, 1}}, -0.01f, {0.002f, 0.004f, 0.006f}, {0, 0, 0}},
        {{3.f, -4.f, 5.f}, 7, {{1, 1, 1}, {1, 1, 1}, {1, 1, 1}, {1, 1, 1}}, 0.5f, {0.25f, 0.5f, 1.f}, {0, 0, 0}},
    };
    for (int c = 0; c < (int)cases.size(); c++) {
        const Case& k = cases[c];
        size_t n = k.markers.size() / 3;
        std::vector<chrono::fsi::sph::Real4> pos(n);
        for (size_t i = 0; i < n; i++)
            pos[i] = {k.markers[3 * i], k.markers[3 * i + 1], k.markers[3 * i + 2], 0.01f};
        std::vector<OptixInstance> instances(k.count);
        std::vector<OptixTraversableHandle> gas(k.scales.size(), 0);
        std::vector<unsigned int> sbt(k.scales.size());
        for (size_t t = 0; t < sbt.size(); t++) sbt[t] = (unsigned int)(10 * t);
        host::update_fsi_sph_sprite_instances(pos.data(), n, k.count, instances.data(), gas.data(), sbt.data(),
                                              k.scales.data(), (unsigned int)k.scales.size(), k.spacing, k.jitter[0],
                                              k.jitter[1], k.jitter[2], k.origin[0], k.origin[1], k.origin[2]);
        std::printf("0,%d,%zu,%zu,%zu,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g", c, n, k.count, k.scales.size(), k.spacing,
                    k.jitter[0], k.jitter[1], k.jitter[2], k.origin[0], k.origin[1], k.origin[2]);
        for (auto& s : k.scales) std::printf(",%.9g,%.9g,%.9g", s.x, s.y, s.z);
        for (float v : k.markers) std::printf(",%.9g", v);
        std::printf("\n");
        for (size_t i = 0; i < k.count; i++) {
            const OptixInstance& o = instances[i];
            std::printf("1,%d,%zu,%u,%u,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g\n", c, i, o.sbtOffset / 10, o.instanceId, o.transform[3],
                        o.transform[7], o.transform[11], o.transform[0], o.transform[5], o.transform[10]);
        }
    }
    struct Estimate { size_t markers; double source; float render; };
    const Estimate estimates[] = {{0, 0.01, 0.01f},   {10, 0.01, 0.f},     {10, 0.01, -1.f},  {10, 0.01, 0.02f},
                                  {10, 0.02, 0.01f},  {1000, 0.01, 0.015f}, {7, 0.01, 0.01f},  {3, 0.0, 0.01f},
                                  {5, 1e300, 1e-30f}, {1, 0.01, 0.0099f},  {12, 0.02, 0.01f}, {12, 0.02, 0.04f},
                                  {123456, 0.013, 0.007f}, {2, 0.5, 0.39685f},
                                  // above 2^32 and above 2^64, then a NaN source and a NaN drawn spacing
                                  {5, 1.0, 1e-5f}, {5, 1.0, 1e-7f}, {3, std::nan(""), 1e-30f}, {3, 0.01, std::nanf("")}};
    for (auto& e : estimates)
        std::printf("2,%zu,%.17g,%.9g,%zu\n", e.markers, e.source, e.render, host::EstimateFsiSphRenderCount(e.markers, e.source, e.render));
    return 0;
}
CPP
"$compiler" -std=c++17 -O2 -g0 -ffp-contract=off -I"$out" "$out/sprites.cpp" -o "$out/sprites"
"$out/sprites" > "$out/cpp.csv"
