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
flags=(-std=c++17 -O0 -g0 -DNDEBUG -I"$root/src" -I"$root/src/chrono/collision/bullet"
       -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" -isystem "$eigen")
libs=(-L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle_cosim -lChrono_vehicle -lChrono_core)
mpi=(mpirun --oversubscribe)
[ "$(id -u)" = 0 ] && mpi+=(--allow-run-as-root)

mpicxx "${flags[@]}" "$here/vehicle-cosim-exchange.cpp" "${libs[@]}" -o "$tmp/exchange"
timeout 90 "${mpi[@]}" -n 2 "$tmp/exchange"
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
OBJ="$tmp/models" bash "$here/vehicle-cosim-tracked-steps.sh" "$build" "$out"

if [[ -n ${3:-} ]]; then
    # Replay the pre-fix M113 setup using the same solver, model objects and compiler
    # as the new run. The unconverged 100-iteration solver amplifies compiler-dependent
    # rounding over a continuous trajectory, so comparing two fresh runs is important.
    old=$(realpath "$3")
    sed -n '/^cat >.*tracked.cpp/,/^CPP$/p' "$old/src/tests/rust/vehicle-cosim-tracked-steps.sh" | sed '1d;$d' > "$tmp/old.cpp"
    mpicxx -I"$old/src" "${flags[@]}" -O2 -DCH_API_COMPILE_MODELS -c "$tmp/old.cpp" -o "$tmp/old.o"
    mpicxx -I"$old/src" "${flags[@]}" -DCH_API_COMPILE_VEHICLE -rdynamic \
        "$tmp/old.o" "$old/src/chrono_vehicle/ChVehicle.cpp" "$old"/src/chrono_vehicle/cosim/ChVehicleCosim{TerrainNode,TrackedMBSNode}.cpp \
        "$old/src/chrono_vehicle/cosim/mbs/ChVehicleCosimTrackedVehicleNode.cpp" "$tmp/models"/*.o "${libs[@]}" -o "$tmp/old"
    mkdir "$tmp/vdata"
    for e in "$root/data/vehicle"/*; do ln -s "$e" "$tmp/vdata/"; done
    ln -s "$root/data/vehicle" "$tmp/vdata/vehicle"
    (cd "$tmp" && OMPI_MCA_btl=self,vader "${mpi[@]}" -n 2 "$tmp/old" 36 "$tmp/before" "$root/data" "$tmp/vdata" 0 0.59 0 > "$tmp/old.log")
    cp "$tmp/before.csv" "$out/before.csv"
fi
python3 "$here/vehicle-cosim-regression.py" "$out" "$root/rust/tests"
