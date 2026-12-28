#!/usr/bin/env bash
# Usage: bash wheeled-sync.sh BUILD OUT (shared Chrono_core and Chrono_vehicle)
# The JSON HMMWV (HMMWV_Vehicle_4WD.json: double wishbones, Pitman arm, simple brakes, 4WD shaft driveline) with
# HMMWV_EngineShafts.json and HMMWV_AutomaticTransmissionShafts.json in a ChPowertrainAssembly, HMMWV_TMeasyTire.json
# on every wheel and a flat RigidTerrain patch (friction 0.9f), stepped by WheeledVehicle::Synchronize and Advance for
# 2.6 s in steps of 1 ms from rest at (0, 0, 0.5). Driver inputs (time t in s):
#   throttle 0 until 0.2 s, then (t - 0.2) / 0.3 up to 1, held until 2.2 s, then 0;
#   steering 0.6 sin(2 pi (t - 0.4)) after 0.4 s, 0 after 1.65 s; braking 0 until 2.3 s, then 0.8.
# The transmission shifts up once the shift latency of 1 s has passed and the ingear shaft exceeds 2500 rpm.
# Variant 0 uses the ChVehicle default solver (Barzilai-Borwein, 150 iterations); variant 1 the same solver with
# 2000 iterations, which separates modelling differences from solver noise; variant 2 the same solver with 4096
# iterations, with a separate convergence check at the steering jump (see --steering).
# OUT/sync.csv, headerless, 17 significant digits, one row every 20 steps and at step 0 (after Initialize, before the
# first Synchronize):
#   variant, step, time, chassis reference position xyz, rotation e0..e3, GetSpeed, spindle omegas FL FR RL RR,
#   gear, engine motorshaft speed, transmission motorshaft speed, driveline driveshaft speed,
#   powertrain output torque, vehicle mass, last step whose Advance changed the gear (-1 before any shift).
# OUT/state.csv, headerless, 17 significant digits, variant 0 only: the state that a restart needs, on the same steps.
# OUT/converged.csv: the same state rows for variant 2 (first column 2).
#   First a row "0,-1,nb,ns,nt" with the mass of each moving body (sys->GetBodies() order, fixed bodies left out) and
#   the inertia of each shaft (sys->GetShafts() order). Then per step: 0, step, time, time of the last Synchronize
#   (last_x of the steering ChFunctionSetpoint, 0 before the first), steering setpoint Y and Y_dx, gear, time of the
#   last gear shift (0 before any), powertrain output torque, throttle of the thermal engine (the input of the last
#   Synchronize, which the next Synchronize reads through GetOutputMotorshaftTorque), GetOutputMotorshaftTorque; per moving body COM position xyz, rotation e0..e3,
#   COM velocity xyz, angular velocity in world axes xyz; per shaft angle and speed; per tire (axle order, left then
#   right) the Dahl bristle states brx, bry and the force and moment of the last Advance in the contact frame
#   (m_tireforce, zero out of contact); per brake (axle order, left then right) GetBrakeTorque, the torque of the
#   last Synchronize, which ChLinkLockBrake applies in the next step.
# OUT/names.txt lists the body and shaft names in the order of state.csv.
# BUILD OUT --steering [4096 16384] writes the 1.64–1.66 s window at each requested solver budget after
# 1640 common steps at 4096. It also writes controls for the raw and normalized initial frames. See wheeled-windows.md.
set -euo pipefail
build=$(realpath "${1:?Provide the shared Chrono build directory with Chrono_vehicle}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
here=$(cd "$(dirname "$0")" && pwd)
repo=$(cd "$here/../../.." && pwd)
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/wheeled-sync.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
# Match Eigen's vector alignment to Chrono when the library targets the local CPU.
# GEN_ARCH_FLAGS also covers non-Ninja or explicitly configured library builds.
arch=
if [[ -r "$build/build.ninja" ]]; then
    arch=$(grep -m1 -o -E -- '-march=[A-Za-z0-9_-]+' "$build/build.ninja" || true)
fi
read -r -a flags <<< "${GEN_ARCH_FLAGS-$arch}"
"${CXX:-$compiler}" -std=c++17 -O1 -DNDEBUG -ffp-contract=off "${flags[@]}" -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" \
    -isystem "$eigen" "$here/wheeled-windows.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$tmp/sync"
case ${3:-sync} in
    --steering)
        shift 3
        if (($# == 0)); then set -- 4096 16384; fi
        python3 - "$repo/data/vehicle/hmmwv/vehicle/HMMWV_Vehicle_4WD.json" "$tmp/normalized.json" <<'PYTHON'
import math, pathlib, sys
source = pathlib.Path(sys.argv[1]).read_text()
q = "0.98699637, 0, 0.16074256, 0"
assert source.count(q) == 1
w, _, y, _ = map(float, q.split(","))
n = math.hypot(w, y)
pathlib.Path(sys.argv[2]).write_text(source.replace(q, f"{w/n:.17g}, 0, {y/n:.17g}, 0"))
PYTHON
        "$tmp/sync" "$repo" "$out" steering "$tmp/normalized.json" "$@"
        ;;
    --windows|--refresh)
        mode=relocate
        if [[ $3 == --refresh ]]; then mode=refresh; fi
        shift 3
        if (($# == 0)); then set -- 149 150 151 4096; fi
        "$tmp/sync" "$repo" "$out" "$mode" "$@"
        ;;
    mixed) "$tmp/sync" "$repo" "$out" mixed | grep -v '^Loaded' > "$out/relocate.csv" ;;
    sync) "$tmp/sync" "$repo" "$out" sync | grep -v '^Loaded' > "$out/sync.csv" ;;
    *) echo "Unknown scenario: $3" >&2; exit 1 ;;
esac
