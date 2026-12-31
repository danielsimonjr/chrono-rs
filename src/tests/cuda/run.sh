#!/usr/bin/env bash
# Usage: cuda-tests.sh SOURCE BUILD OUT. Builds the CUDA modules and runs their tests on the GPU.
set -uo pipefail
src=$(realpath "$1"); build=$2; out=$3
mkdir -p "$build" "$out"; build=$(realpath "$build"); out=$(realpath "$out"); fail=0
nvidia-smi -L || exit 1
nvcc --version | tail -2
cmake -S "$src" -B "$build" -G Ninja -DCMAKE_BUILD_TYPE=Release -DBUILD_SHARED_LIBS=ON \
  -DCMAKE_C_COMPILER_LAUNCHER=ccache -DCMAKE_CXX_COMPILER_LAUNCHER=ccache -DCMAKE_CUDA_COMPILER_LAUNCHER=ccache \
  -DBUILD_DEMOS=OFF -DBUILD_BENCHMARKING=OFF -DBUILD_TESTING=ON -DBUILD_TESTING_BASE=OFF -DBUILD_TESTING_FEA=OFF \
  -DCHRONO_GPU_BACKEND=CUDA -DCH_ENABLE_MODULE_FEA=ON -DCH_ENABLE_MODULE_FSI=ON -DCH_ENABLE_MODULE_FSI_SPH=ON \
  -DCH_ENABLE_MODULE_DEM=ON -DCH_ENABLE_MODULE_VEHICLE=ON -DCH_ENABLE_MODULE_VEHICLE_MODELS=ON \
  -DCH_ENABLE_MODULE_SENSOR=ON -DCH_USE_SENSOR_OPTIX=ON -DCH_USE_SENSOR_VULKAN_RT=OFF \
  -DOptiX_INSTALL_DIR="${OptiX_INSTALL_DIR:-/opt/optix}" -DEIGEN3_INCLUDE_DIR=/usr/include/eigen3 \
  2>&1 | tee "$out/configure.log"
[ "${PIPESTATUS[0]}" = 0 ] || { echo "FAILED configure"; exit 1; }
for want in "SCM GPU backend: CUDA" "OptiX include directory"; do
  grep -q "$want" "$out/configure.log" || { echo "FAILED: configure did not report '$want'"; fail=1; }
done
cmake --build "$build" --parallel "$(nproc)" -- -k 0 > "$out/build.log" 2>&1 || { echo "FAILED build"; grep -nE 'error|FAILED' "$out/build.log" | head -40; fail=1; }
ctest --test-dir "$build" -N | tail -1
ctest --test-dir "$build" -L 'sph|dem|vehicle|sensor' --no-tests=error --timeout 3600 --output-on-failure \
  --output-junit "$out/ctest.xml" 2>&1 | tee "$out/ctest.log" | grep -vE '^\s+Start'
[ "${PIPESTATUS[0]}" = 0 ] || fail=1
for t in "scm-rays.sh $build --cuda" "dem-speed-check.sh --cuda"; do
  n=${t%%.sh*}
  bash "$src/src/tests/rust/"$t > "$out/$n.log" 2>&1; rc=$?
  echo "$n exit $rc"; [ $rc = 0 ] || { tail -30 "$out/$n.log"; fail=1; }
done
exit $fail
