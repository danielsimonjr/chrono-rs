#!/usr/bin/env bash
# Usage: bash vehicle-cosim-regression.sh BUILD OUT [ARCHIVED_TREE]
# Shared Chrono_vehicle_cosim with CH_USE_SIMD=OFF, Open MPI and GCC.
set -euo pipefail
here=$(dirname "$(realpath "$0")")
build=$(realpath "${1:?Provide a Chrono_vehicle_cosim build}")
mkdir -p "${2:?Provide an output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/vehicle-cosim-regression.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
export OMP_NUM_THREADS=1
# Single-node co-simulation tests should not probe InfiniBand transports, which
# fail in a tight retry loop under an 8 MiB memlock limit (ulimit -l) on RDMA hosts.
export UCX_TLS="${UCX_TLS:-self,sm,tcp}"
export OMPI_MCA_btl_openib_allow_ib="${OMPI_MCA_btl_openib_allow_ib:-0}"
flags=(-std=c++17 -O0 -g0 -DNDEBUG -I"$root/src" -I"$root/src/chrono/collision/bullet"
       -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" -isystem "$eigen")
libs=(-L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle_cosim -lChrono_vehicle -lChrono_core)
mpi=(mpirun --oversubscribe)
[ "$(id -u)" = 0 ] && mpi+=(--allow-run-as-root)

mpicxx "${flags[@]}" "$here/vehicle-cosim-exchange.cpp" "${libs[@]}" -o "$tmp/exchange"
timeout 90 "${mpi[@]}" -n 2 "$tmp/exchange"
timeout 90 "${mpi[@]}" -n 4 "$tmp/exchange" --wheeled
status=0
timeout 30 "${mpi[@]}" -n 2 "$tmp/exchange" --overflow >"$tmp/rejected.log" 2>&1 || status=$?
if [[ $status == 0 || $status == 124 ]] || ! grep -q 'Invalid co-simulation object count' "$tmp/rejected.log"; then
    cat "$tmp/rejected.log"
    exit 1
fi

# A tracked and a wheeled node each create a Bullet collision system. Check
# those allocations separately, with no Open MPI runtime or vehicle data.
g++ "${flags[@]}" -g1 -fsanitize=address,undefined -fno-omit-frame-pointer \
    "$here/bullet-collision-lifetime.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/bullet-lifetime"
ASAN_OPTIONS=detect_leaks=1:halt_on_error=1 UBSAN_OPTIONS=halt_on_error=1 "$tmp/bullet-lifetime"

# Exercise the real MPI rank lookup and the shared-library constructors.
mpicxx "${flags[@]}" "$here/vehicle-cosim-ownership.cpp" "${libs[@]}" -o "$tmp/ownership-mpi"
timeout 90 "${mpi[@]}" -n 1 "$tmp/ownership-mpi" "$root/data"

# Instrument every constructor in the node hierarchy. Export the instrumented
# methods to the shared model factories which invoke ChVehicle's base constructor.
# PMIx worker allocations survive MPI_Finalize and __lsan_disable is thread-local.
# Isolate MPI startup by wrapping only the base node's rank lookup in this run.
mpicxx "${flags[@]}" -g1 -DCH_API_COMPILE_VEHICLE -DCHRONO_TEST_SINGLE_RANK \
    -rdynamic -Wl,--wrap=MPI_Comm_rank -fsanitize=address,undefined -fno-omit-frame-pointer \
    "$here/vehicle-cosim-ownership.cpp" "$root/src/chrono_vehicle/ChVehicle.cpp" \
    "$root"/src/chrono_vehicle/cosim/ChVehicleCosim{BaseNode,TrackedMBSNode,WheeledMBSNode}.cpp \
    "$root"/src/chrono_vehicle/cosim/mbs/ChVehicleCosim{Tracked,Wheeled}VehicleNode.cpp \
    "${libs[@]}" -o "$tmp/ownership"
ASAN_OPTIONS=detect_leaks=1:halt_on_error=1 UBSAN_OPTIONS=halt_on_error=1 "$tmp/ownership" "$root/data"

CHECK_CHASSIS=1 bash "$here/vehicle-cosim-tracked.sh" "$build" "$out"
MATCH_ARCHIVE="${3:-}" OBJ="$tmp/models" bash "$here/vehicle-cosim-tracked-steps.sh" "$build" "$out"

# Check the compliant default and an explicitly selected solver on the same two ranks.
timeout 180 bash "$here/vehicle-cosim-tracked-steps.sh" "$build" "$out" --two-connectors

python3 "$here/vehicle-cosim-regression.py" "$out" "$root/rust/tests"
