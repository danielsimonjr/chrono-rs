#!/usr/bin/env bash
# Host reference for EstimateMemUsage of ChSystemDem. No CUDA compiler or
# device required: the generator extracts the vector declarations of
# ChSystemDem_impl.h and ChSystemDemMesh_impl.h and the code that sizes them
# (initializeSpheres of ChDemSMC.cu without the kernel launch, partitionBD
# of ChSystemDem_impl.cpp and initializeTriangles of ChSystemDemMesh_impl.cpp)
# and compiles them with g++ and the real TRACK_VECTOR_RESIZE.
# Run: dem-memory.sh BUILD OUT   (BUILD is unused)
# Rows: grains, subdomains, friction mode, recording, rolling, Chung,
# triangles (-1 without mesh support), bytes.
set -euo pipefail
root=$(cd "$(dirname "$0")/../../.." && pwd)
out=${2:?Provide the output directory}
mkdir -p "$out"
tmp=$(mktemp -d "${TMPDIR:-/tmp}/dem-memory.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
dem=$root/src/chrono_dem
grep -hE '^    std::vector<.*gpuallocator<' "$dem/physics/ChSystemDem_impl.h" "$dem/physics/ChSystemDemMesh_impl.h" |
    grep -v 'BC_' > "$tmp/vectors.inc"
# From the first tracked vector to the end of the recording buffers, without
# the block that converts positions on the device.
sed -n '/^    TRACK_VECTOR_RESIZE(sphere_owner_SDs/,/make sure the right pointers are packed/p' "$dem/gpu/ChDemSMC.cu" |
    sed '/temporarily store global positions/,/^    }/d' > "$tmp/spheres.inc"
grep -E '^    TRACK_VECTOR_RESIZE\(SD_' "$dem/physics/ChSystemDem_impl.cpp" > "$tmp/partition.inc"
grep -E '^    TRACK_VECTOR_RESIZE\(' "$dem/physics/ChSystemDemMesh_impl.cpp" > "$tmp/triangles.inc"
test "$(grep -c TRACK_VECTOR_RESIZE "$tmp/spheres.inc")" -eq 35
test "$(wc -l < "$tmp/partition.inc")" -eq 3
test "$(wc -l < "$tmp/triangles.inc")" -eq 5
cat > "$tmp/reference.cpp" <<'CPP'
#include <climits>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <sstream>
#include <string>
#include <vector>
#include "chrono_dem/ChDemDefines.h"
#include "chrono_dem/utils/ChDemUtilities.h"
using namespace chrono::dem;
size_t gran_approx_bytes_used = 0;
template <class T> using gpuallocator = std::allocator<T>;
typedef unsigned char not_stupid_bool;
struct Soup { unsigned int nTrianglesInSoup = 0; };
struct Params {
    CHDEM_FRICTION_MODE friction_mode;
    CHDEM_ROLLING_MODE rolling_mode;
    bool recording_contactInfo;
};
struct System {
    CHDEM_VERBOSITY verbosity = CHDEM_VERBOSITY::QUIET;
    Params params; Params* gran_params = &params;
    Soup soup; Soup* meshSoup = &soup;
    CHDEM_TIME_INTEGRATOR time_integrator;
    unsigned int nSpheres = 0, nSDs = 0;
    double LENGTH_SU2UU = 1, TIME_SU2UU = 1;
    bool defragment_on_start = true;
    std::vector<float3> user_sphere_ang_vel, user_friction_history;
    std::vector<unsigned int> user_partner_map;
#include "vectors.inc"
    void defragment_initial_positions() {}
    void defragment_friction_history(unsigned int) {}
    void partition() {
#include "partition.inc"
    }
    void spheres() {
#include "spheres.inc"
    }
    void triangles() {
#include "triangles.inc"
    }
};
int main() {
    const unsigned int sizes[][2] = {{1, 8}, {1000, 96}, {123457, 3960}, {20000000, 1234568}};
    const CHDEM_FRICTION_MODE modes[] = {CHDEM_FRICTION_MODE::FRICTIONLESS, CHDEM_FRICTION_MODE::SINGLE_STEP, CHDEM_FRICTION_MODE::MULTI_STEP};
    for (auto& size : sizes)
        for (int mode = 0; mode < 3; mode++)
            for (int flags = 0; flags < 8; flags++)
                for (int triangles : {-1, 0, 5120}) {
                    // The largest system only without its slot vectors.
                    if (size[0] > 1000000 && (mode || flags & 1)) continue;
                    gran_approx_bytes_used = 0;
                    System s;
                    s.params = {modes[mode], flags & 2 ? CHDEM_ROLLING_MODE::SCHWARTZ : CHDEM_ROLLING_MODE::NO_RESISTANCE, (flags & 1) != 0};
                    s.time_integrator = flags & 4 ? CHDEM_TIME_INTEGRATOR::CHUNG : CHDEM_TIME_INTEGRATOR::CENTERED_DIFFERENCE;
                    s.nSpheres = size[0];
                    s.nSDs = size[1];
                    s.partition();
                    s.spheres();
                    if (triangles >= 0) {
                        s.soup.nTrianglesInSoup = triangles;
                        s.triangles();
                    }
                    std::printf("%u,%u,%d,%d,%d,%d,%d,%zu\n", size[0], size[1], mode, flags & 1, flags >> 1 & 1, flags >> 2 & 1, triangles, gran_approx_bytes_used);
                }
}
CPP
g++ -std=c++17 -O1 -I"$root/src" -I"$tmp" -o "$tmp/reference" "$tmp/reference.cpp"
"$tmp/reference" > "$out/dem-memory.csv"
