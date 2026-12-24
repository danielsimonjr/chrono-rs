#!/usr/bin/env bash
# Host reference for the damping factor beta of the material-based DEM law.
# No CUDA compiler or device required: the generator extracts the two lines
# that derive beta from the restitution coefficient, in
# calcSphereNormalForces_matBased of ChDemSMC.cuh (sphere pairs, with PI_F
# of the same file) and addBCForces_Sphere_matBased of
# ChDemBoundaryConditions.cuh (boundaries, with GPU_PI_F of
# chrono/gpu/ChGpuRuntime.h), keeps their float arithmetic, and compiles
# them with g++. The restitution is stored as float, as in the C++.
# Run: dem-restitution.sh BUILD OUT   (BUILD is unused)
# Rows: restitution (as float), beta of the pair line, beta of the boundary
# line.
set -euo pipefail
root=$(cd "$(dirname "$0")/../../.." && pwd)
out=${2:?Provide the output directory}
mkdir -p "$out"
tmp=$(mktemp -d "${TMPDIR:-/tmp}/dem-restitution.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
gpu=$root/src/chrono_dem/gpu
grep -E '^#define PI_F ' "$gpu/ChDemSMC.cuh" > "$tmp/beta.inc"
grep -E '^#define GPU_PI_F ' "$root/src/chrono/gpu/ChGpuRuntime.h" >> "$tmp/beta.inc"
grep -E '^#define EPSILON ' "$gpu/ChDemGpuMathUtils.cuh" >> "$tmp/beta.inc"
test "$(wc -l < "$tmp/beta.inc")" -eq 3
{
    echo 'inline float pair_beta(const Params* gran_params) {'
    grep -E '^ *float loge = \(gran_params->COR_s2s_SU < EPSILON\)' "$gpu/ChDemSMC.cuh"
    grep -E '^ *beta = loge / sqrt\(loge \* loge \+ PI_F \* PI_F\);' "$gpu/ChDemSMC.cuh" | sed 's/^ *beta =/    return/'
    echo '}'
    echo 'inline float wall_beta(const Params* gran_params) {'
    grep -E '^ *float loge = \(gran_params->COR_s2w_SU < EPSILON\)' "$gpu/ChDemBoundaryConditions.cuh" | head -1
    grep -E '^ *float beta = loge / sqrt\(loge \* loge \+ GPU_PI_F \* GPU_PI_F\);' "$gpu/ChDemBoundaryConditions.cuh" | head -1 | sed 's/^ *float beta =/    return/'
    echo '}'
} >> "$tmp/beta.inc"
test "$(grep -c 'loge' "$tmp/beta.inc")" -eq 4
cat > "$tmp/reference.cpp" <<'CPP'
#include <cmath>
#include <cstdio>
using std::log;
using std::sqrt;
struct Params { float COR_s2s_SU, COR_s2w_SU; };
#include "beta.inc"
int main() {
    const double cors[] = {0, 1e-9, 1e-7, 1.00000001e-7, 1e-6, 1e-3, 0.01, 0.05, 0.1, 0.2, 0.25, 0.3, 0.33, 0.4, 0.5,
                           0.6, 0.66, 0.7, 0.75, 0.8, 0.85, 0.9, 0.95, 0.97, 0.99, 0.999, 0.9999, 1};
    for (double c : cors) {
        Params p{(float)c, (float)c};
        std::printf("%.17g,%.17g,%.17g\n", (double)p.COR_s2s_SU, (double)pair_beta(&p), (double)wall_beta(&p));
    }
    for (int k = 1; k < 200; k++) {
        Params p{(float)(k / 200.0), (float)(k / 200.0)};
        std::printf("%.17g,%.17g,%.17g\n", (double)p.COR_s2s_SU, (double)pair_beta(&p), (double)wall_beta(&p));
    }
}
CPP
g++ -std=c++17 -O1 -I"$tmp" "$tmp/reference.cpp" -o "$tmp/reference"
"$tmp/reference" | awk '!seen[$0]++' > "$out/dem-restitution.csv"
