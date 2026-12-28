#!/usr/bin/env bash
# Run with --cuda for CUB and device allocations. The default host allocator
# Set DEM_SPEED_CONTROL=1 to sample the warmed allocator without the repeated queries.
# and reduction double test the production function's allocation lifetime.
set -euo pipefail
src=${CHRONO_ROOT:-$(cd "$(dirname "$0")/../../.." && pwd)}/src/chrono_dem/gpu
out=$(mktemp -d)
trap 'rm -rf -- "$out"' EXIT
sed -n '/^__global__ void compute_absv(/,/^}/p; /^__host__ float ChSystemDem_impl::get_max_vel()/,/^}/p' \
    "$src/ChDemSMC.cu" > "$out/speed.inc"
driver="$(dirname "$0")/dem-speed-check.cpp"
case "${1:-}" in
    --cuda)
        command -v nvcc >/dev/null || { echo 'SKIP: nvcc unavailable' >&2; exit 77; }
        nvcc -std=c++17 -lineinfo -x cu -I"$out" "$driver" -o "$out/speed"
        if command -v compute-sanitizer >/dev/null; then
            compute-sanitizer --tool memcheck --leak-check full --error-exitcode 1 "$out/speed"
            exit $?
        fi
        ;;
    "")
        # Simulate the launch by iterating the same thread indices on the host.
        sed -i 's/compute_absv<<<.*>>>/for (threadIdx.x = 0; threadIdx.x < nSpheres; ++threadIdx.x) compute_absv/' "$out/speed.inc"
        "${CXX:-c++}" -std=c++17 -O2 -I"$out" "$driver" -o "$out/speed"
        ;;
    *) echo "Usage: $0 [--cuda]" >&2; exit 2 ;;
esac
"$out/speed"
