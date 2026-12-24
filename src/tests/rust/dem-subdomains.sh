#!/usr/bin/env bash
# Host reference for the subdomains that a DEM grain overlaps. No CUDA
# compiler or device required: the generator extracts SDTripletID from
# ChDemHelpers.cuh and figureOutTouchedSD from ChDemSMC.cuh, gives them
# host stand-ins for int3 and the parameter block, and compiles them with g++.
# Run: dem-subdomains.sh BUILD OUT   (BUILD is unused)
# Rows: case, subdomains along X, Y and Z, subdomain edges in SU, radius in
# SU, owner triplet, offset in SU, then the eight slots of the C++ array
# (-1 for NULL_CHDEM_ID). Offsets clamped into the edge appear once.
set -euo pipefail
root=$(cd "$(dirname "$0")/../../.." && pwd)
out=${2:?Provide the output directory}
mkdir -p "$out"
tmp=$(mktemp -d "${TMPDIR:-/tmp}/dem-subdomains.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
gpu=$root/src/chrono_dem/gpu
host() { sed -E 's/inline __device__//g; s/ChSystemDem_impl::GranParamsPtr/GranParamsPtr/g'; }
grep -E '^#define (MAX_SDs_TOUCHED_BY_SPHERE|NULL_CHDEM_ID) ' "$root/src/chrono_dem/ChDemDefines.h" > "$tmp/sd.inc"
test "$(wc -l < "$tmp/sd.inc")" -eq 2
sed -n '/^inline __device__ unsigned int SDTripletID(const int i, const int j, const int k,/,/^}/p' "$gpu/ChDemHelpers.cuh" | host >> "$tmp/sd.inc"
sed -n '/^inline __device__ void figureOutTouchedSD(/,/^}/p' "$gpu/ChDemSMC.cuh" | host >> "$tmp/sd.inc"
test "$(grep -c '^}' "$tmp/sd.inc")" -eq 2
cat > "$tmp/reference.cpp" <<'CPP'
#include <climits>
#include <cstdio>
struct int3 { int x, y, z; };
struct Params {
    unsigned int sphereRadius_SU;
    unsigned int SD_size_X_SU, SD_size_Y_SU, SD_size_Z_SU;
    unsigned int nSDs_X, nSDs_Y, nSDs_Z;
};
using GranParamsPtr = const Params*;
#include "sd.inc"
int main() {
    // Grains smaller than a subdomain, a radius of half an edge, and grains
    // wider than a subdomain, which skip their owner.
    const Params cases[] = {{3, 10, 12, 14, 4, 4, 4}, {3, 6, 6, 6, 2, 2, 2}, {5, 8, 8, 8, 3, 3, 3}};
    for (int c = 0; c < 3; c++) {
        const Params& p = cases[c];
        const unsigned int size[3] = {p.SD_size_X_SU, p.SD_size_Y_SU, p.SD_size_Z_SU};
        const int n[3] = {(int)p.nSDs_X, (int)p.nSDs_Y, (int)p.nSDs_Z};
        const int owners[4][3] = {{0, 0, 0}, {n[0] - 1, n[1] - 1, n[2] - 1}, {1, n[1] - 1, 0}, {0, 1, n[2] - 1}};
        for (const auto& o : owners) {
            int offsets[3][7];
            for (int a = 0; a < 3; a++) {
                const int r = (int)p.sphereRadius_SU, e = (int)size[a];
                const int v[7] = {0, r - 1, r, r + 1, e - r - 1, e - r, e - 1};
                for (int k = 0; k < 7; k++) offsets[a][k] = v[k] < 0 ? 0 : (v[k] >= e ? e - 1 : v[k]);
            }
            for (int i = 0; i < 7; i++)
                for (int j = 0; j < 7; j++)
                    for (int k = 0; k < 7; k++) {
                        unsigned int sds[MAX_SDs_TOUCHED_BY_SPHERE];
                        for (auto& s : sds) s = NULL_CHDEM_ID;
                        const int3 owner = {o[0], o[1], o[2]};
                        figureOutTouchedSD(offsets[0][i], offsets[1][j], offsets[2][k], owner, sds, &p);
                        std::printf("%d,%u,%u,%u,%u,%u,%u,%u,%d,%d,%d,%d,%d,%d", c, p.nSDs_X, p.nSDs_Y, p.nSDs_Z, size[0], size[1], size[2],
                                    p.sphereRadius_SU, o[0], o[1], o[2], offsets[0][i], offsets[1][j], offsets[2][k]);
                        for (unsigned int s : sds) std::printf(",%lld", s == NULL_CHDEM_ID ? -1LL : (long long)s);
                        std::printf("\n");
                    }
        }
    }
}
CPP
g++ -std=c++17 -O1 -I"$tmp" "$tmp/reference.cpp" -o "$tmp/reference"
"$tmp/reference" | awk '!seen[$0]++' > "$out/dem-subdomains.csv"
