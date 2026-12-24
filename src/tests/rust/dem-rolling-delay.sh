#!/usr/bin/env bash
# Host reference for the delay of rolling resistance in the material-based
# DEM contacts. No CUDA compiler or device required: the generator extracts
# evaluateRollingFriction from ChDemSMC.cuh (sphere pairs, with PI_F of the
# same file) and EvaluateRollingFriction from ChDemBoundaryConditions.cuh
# (planes and cylinders, with GPU_PI_F of chrono/gpu/ChGpuRuntime.h), turns
# float into double like the other DEM generators, and compiles them with g++.
# Run: dem-rolling-delay.sh BUILD OUT   (BUILD is unused)
# Rows: kind (0 pair, 1 boundary), E_eff, R_eff, beta, m_eff, contact time,
# 1 if rolling resistance applies, then t_collision of the pair function
# (-1 when its damping ratio is at least one, where it sets no time).
set -euo pipefail
root=$(cd "$(dirname "$0")/../../.." && pwd)
out=${2:?Provide the output directory}
mkdir -p "$out"
tmp=$(mktemp -d "${TMPDIR:-/tmp}/dem-rolling-delay.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
gpu=$root/src/chrono_dem/gpu
host() { sed -E 's/inline __device__//g; s/\bfloat\b/double/g; s/([0-9.])f\b/\1/g; s/\bsqrtf\b/sqrt/g; s/\bpowf\b/pow/g'; }
grep -E '^#define PI_F ' "$gpu/ChDemSMC.cuh" > "$tmp/delay.inc"
grep -E '^#define GPU_PI_F ' "$root/src/chrono/gpu/ChGpuRuntime.h" | host >> "$tmp/delay.inc"
test "$(wc -l < "$tmp/delay.inc")" -eq 2
sed -n '/^inline __device__ bool evaluateRollingFriction(/,/^}/p' "$gpu/ChDemSMC.cuh" | host |
    sed 's/ChSystemDem_impl::GranParamsPtr/GranParamsPtr/' >> "$tmp/delay.inc"
sed -n '/^inline __device__ bool EvaluateRollingFriction(/,/^}/p' "$gpu/ChDemBoundaryConditions.cuh" | host |
    sed 's/ChSystemDem_impl::GranParamsPtr/GranParamsPtr/' >> "$tmp/delay.inc"
test "$(grep -c '^}' "$tmp/delay.inc")" -eq 2
cat > "$tmp/reference.cpp" <<'CPP'
#include <cmath>
#include <cstdio>
#include <initializer_list>
using std::pow;
using std::sqrt;
struct Params { double LENGTH_UNIT = 1; };
using GranParamsPtr = Params*;
#include "delay.inc"
static void put(double v) { std::printf(",%.17g", v); }
int main() {
    Params params;
    // Restitution 0.05 to 1 and beyond the critical damping of the pair law.
    const double betas[] = {0, -0.1, -0.30409883228297696, -0.69, -0.70710678, -0.8, -0.95};
    const double moduli[] = {1e5, 2e7, 7e10};
    const double radii[] = {0.005, 0.05, 0.5};
    const double masses[] = {1e-4, 0.01, 2};
    for (int kind = 0; kind < 2; kind++)
        for (double E : moduli)
            for (double R : radii)
                for (double m : masses)
                    for (double beta : betas) {
                        // Contact times below, at and above t_collision.
                        double t = -1;
                        evaluateRollingFriction(&params, E, R, beta, m, 0, t);
                        const double times[] = {0, t > 0 ? 0.5 * t : 1e-6, t > 0 ? t : 1e-3, t > 0 ? 1.5 * t : 1};
                        for (double contact : times) {
                            double tc = -1;
                            bool on = kind == 0 ? evaluateRollingFriction(&params, E, R, beta, m, contact, tc)
                                                : EvaluateRollingFriction(&params, E, R, beta, m, contact);
                            std::printf("%d", kind);
                            for (double v : {E, R, beta, m, contact, on ? 1.0 : 0.0, tc}) put(v);
                            std::printf("\n");
                        }
                    }
}
CPP
g++ -std=c++17 -O0 -ffp-contract=off -fno-fast-math -I"$tmp" -o "$tmp/reference" "$tmp/reference.cpp"
"$tmp/reference" > "$out/dem-rolling-delay.csv"
