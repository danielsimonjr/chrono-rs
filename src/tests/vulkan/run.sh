#!/usr/bin/env bash
# Usage: run.sh SOURCE BUILD OUT. Runs the Vulkan tests of Chrono::Sensor and Chrono::VSG on an NVIDIA GPU.
# VSG_SOURCE and VSG_BUILD select an existing headless VulkanSceneGraph build. Otherwise the script builds VSG_TAG.
set -uo pipefail
src=$(realpath "$1"); build=$2; out=$3
mkdir -p "$build" "$out"; build=$(realpath "$build"); out=$(realpath "$out"); fail=0
VK_DRIVER_FILES=$(bash "$src/src/tests/vulkan/nvidia-icd.sh") || exit 1
export VK_DRIVER_FILES
export CMAKE_C_COMPILER_LAUNCHER=ccache CMAKE_CXX_COMPILER_LAUNCHER=ccache

cmake -S "$src" -B "$build" -G Ninja -DCMAKE_BUILD_TYPE=Release -DBUILD_SHARED_LIBS=ON \
  -DBUILD_DEMOS=OFF -DBUILD_BENCHMARKING=OFF -DBUILD_TESTING=ON -DBUILD_TESTING_BASE=OFF -DBUILD_TESTING_FEA=OFF \
  -DCH_ENABLE_MODULE_FEA=ON -DCH_ENABLE_MODULE_SENSOR=ON -DCH_ENABLE_MODULE_VEHICLE=ON -DCH_ENABLE_MODULE_VEHICLE_MODELS=ON \
  -DCH_USE_SENSOR_OPTIX=OFF -DCH_USE_SENSOR_VULKAN_RT=ON -DCH_USE_SENSOR_VULKAN_RT_GPU=ON \
  -DEIGEN3_INCLUDE_DIR="${EIGEN3_INCLUDE_DIR:-/usr/include/eigen3}" 2>&1 | tee "$out/configure.log"
[ "${PIPESTATUS[0]}" = 0 ] || { echo "FAILED configure"; exit 1; }
grep -q "Vulkan RT shader compiler" "$out/configure.log" || { echo "FAILED: the Vulkan RT renderer is not enabled"; exit 1; }
cmake --build "$build" --parallel "$(nproc)" -- -k 0 > "$out/build.log" 2>&1 \
  || { echo "FAILED build"; grep -nE 'error|FAILED' "$out/build.log" | head -40; fail=1; }

ctest --test-dir "$build" -L sensor --no-tests=error --timeout 1800 --verbose --output-junit "$out/ctest.xml" > "$out/ctest.log" 2>&1 || fail=1
grep -E 'tests passed|\*\*\*' "$out/ctest.log"
# Chrono::Sensor renders on the CPU when it finds no device. Its message is a failure here.
if grep -n "using CPU fallback" "$out/ctest.log"; then echo "FAILED: a sensor test rendered on the CPU"; fail=1; fi

if [ -z "${VSG_SOURCE:-}" ] || [ -z "${VSG_BUILD:-}" ]; then
  export VSG_SOURCE=$build/vsg-source VSG_BUILD=$build/vsg-build
  rm -rf "$VSG_SOURCE" "$VSG_BUILD"
  { git clone --quiet --depth 1 --branch "${VSG_TAG:-v1.1.10}" https://github.com/vsg-dev/VulkanSceneGraph "$VSG_SOURCE" &&
    cmake -S "$VSG_SOURCE" -B "$VSG_BUILD" -G Ninja -DCMAKE_BUILD_TYPE=Release -DBUILD_SHARED_LIBS=OFF \
      -DVSG_SUPPORTS_Windowing=0 -DVSG_SUPPORTS_ShaderCompiler=0 &&
    cmake --build "$VSG_BUILD" --target vsg --parallel "$(nproc)"
  } > "$out/vsg-build.log" 2>&1 || { echo "FAILED VulkanSceneGraph build"; tail -30 "$out/vsg-build.log"; exit 1; }
fi
if bash "$src/src/tests/rust/vsg-offscreen.sh" "$build" "$out/vsg" > "$out/vsg.log" 2>&1; then
  python3 "$src/src/tests/vulkan/compare-vsg.py" "$out/vsg" "$src/rust/tests" || fail=1
else
  echo "FAILED vsg-offscreen"; tail -30 "$out/vsg.log"; fail=1
fi
exit $fail
