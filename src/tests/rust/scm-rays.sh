#!/usr/bin/env bash
# Usage: scm-rays.sh BUILD [--cuda | OUT [--cuda]]. BUILD contains shared Chrono_core.
set -euo pipefail
root=$(cd "$(dirname "$0")/../../.." && pwd)
src=$root/src/chrono_vehicle/terrain
build=$(realpath "${1:?Chrono_core build directory required}")
out=$(mktemp -d)
trap 'rm -rf -- "$out"' EXIT
eigen=${EIGEN3_INCLUDE_DIR:-$(sed -n 's/^EIGEN3_INCLUDE_DIR:[^=]*=//p' "$build/CMakeCache.txt")}
sed -n '/^namespace {$/,/^}  \/\/ namespace$/p' "$src/SCMTerrainRaycastGpu.cpp" > "$out/mesh.inc"
flags=(-I"$root/src" -I"$build" -I"$out" -isystem "$eigen" -I"$root/src/chrono/collision/bullet" -I"$root/src/chrono_thirdparty/yaml-cpp/include")
# Pass an output directory to replay the two-face queries in both ports.
args=()
if [[ -n ${2:-} && $2 != -* ]]; then
    mkdir -p "$2"
    args+=("$2/scm-face-rays.csv")
    shift
fi
case "${2:-}" in
    "")
        # Keep the production work distribution and barriers, substituting host threads for lanes.
        sed -n '/^namespace {$/,/^    results\[ray\] = out;/p' "$src/gpu/SCMRaycastGpuKernels.cu" > "$out/kernel.inc"
        printf '}\n}\n' >> "$out/kernel.inc"
        ;;
    --cuda)
        command -v nvcc >/dev/null || { echo "SKIP: nvcc is unavailable" >&2; exit 77; }
        nvcc -std=c++17 -I"$root/src" -c "$src/gpu/SCMRaycastGpuKernels.cu" -o "$out/kernel.o"
        cuda=$(dirname "$(dirname "$(realpath "$(command -v nvcc)")")")
        flags+=(-DCHECK_DEVICE -I"$cuda/include" "$src/gpu/cuda/SCMRaycastGpuHost.cpp" "$out/kernel.o" -L"$cuda/lib64" -lcudart)
        ;;
    *) echo "Expected --cuda or no option" >&2; exit 2 ;;
esac
"${CXX:-g++}" -std=c++20 -O0 -g0 -DEIGEN_DONT_PARALLELIZE -pthread \
    "$root/src/tests/rust/scm-rays.cpp" "${flags[@]}" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/test"
"$out/test" "${args[@]}"
