#!/usr/bin/env bash
# bash wheel-rig-crm.sh BUILD OUT [--sensitivity]
# The optional C++ control moves the lateral wheel offset by ±1 and ±2 ulps.
# Shared Chrono_core + Chrono_vehicle and Thrust headers. SPH kernels run on
# the host through sph-host-library.sh. No CUDA device or YAML parser required.
# Uses rig_mesh.yaml from rust/tests/wheel-rig-yaml-scenes.txt and the
# terrain_crm*.yaml material/solver choices, with the explicit small patch below.
# Rows: step, time, patch height and offset, SPH AABB min and max xyz, counts
# (SPH, boundary BCE, tire BCE), hub z and vz, assembly force and moment xyz,
# public ReportWheelForce force and moment xyz (zero during the drop). SI units.
set -euo pipefail
build=$(realpath "${1:?Provide the shared Chrono build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=${CXX:-$(setting CMAKE_CXX_COMPILER)}
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/wheel-rig-crm.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/rig.cpp" <<'CPP'
#include <cstdio>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include "chrono/core/ChDataPath.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/utils/ChVehicleUtilsJSON.h"
#include "chrono_vehicle/terrain/CRMTerrain.h"
#include "chrono_vehicle/wheeled_vehicle/test_rig/ChWheelTestRig.h"

using namespace chrono;
using namespace chrono::vehicle;
using Rig = ChWheelTestRig;
static void p(double v) { std::printf(",%.17g", v); }
static void V(const ChVector3d& v) { p(v.x()); p(v.y()); p(v.z()); }

int main(int, char** argv) {
    SetChronoDataPath(std::string(argv[1]) + "/");
    SetVehicleDataPath(std::string(argv[1]) + "/vehicle/");
    std::cout.setstate(std::ios_base::failbit);
    ChSystemSMC sys;
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    sys.SetSolver(std::make_shared<ChSolverSparseQR>());
    auto wheel = ReadWheelJSON(GetVehicleDataFile("hmmwv/wheel/HMMWV_Wheel.json"));
    auto tire = ReadTireJSON(GetVehicleDataFile("hmmwv/tire/HMMWV_RigidMeshTire_Coarse.json"));
    Rig rig(sys, wheel, tire);
    rig.SetStepsize(1e-3);
    rig.SetGravitationalAcceleration(9.8);
    rig.SetNormalLoad(3500);
    rig.SetSettlingTime(0);
    // TerrainParamsCRM defaults match terrain_crm_solver.yaml except as set here.
    Rig::TerrainParamsCRM params;
    params.sph_params.initial_spacing = 0.1;
    params.step_cfd = 2e-4;
    params.mat_props.density = 1700;
    params.mat_props.Young_modulus = 2e6;
    params.mat_props.cohesion_coeff = 1e2;
    params.depth_based_pressure = false;
    rig.SetTerrainCRM({1.6, 0.4, 0.2}, params);
    rig.Initialize(Rig::Mode::TEST, 2.0);
    auto terrain = std::dynamic_pointer_cast<CRMTerrain>(rig.GetTerrain());
    auto hub = rig.m_wheel_assembly->GetHub();
    for (int i = 0; i <= 60; ++i) {
        if (i)
            rig.Advance(1e-3);
        if (i > 2 && i != 5 && i != 10 && i != 55 && i != 56 && i != 57 && i != 60)
            continue;
        const auto& box = rig.GetTerrainSPHBoundingBox();
        auto force = rig.m_wheel_assembly->ReportForces(*terrain);
        auto reported = rig.ReportWheelForce();
        if ((force.force - terrain->GetFsiBodyForce(hub)).Length() > 1e-12 ||
            (force.moment - terrain->GetFsiBodyTorque(hub)).Length() > 1e-12)
            throw std::runtime_error("Tire report differs from FSI spindle reaction");
        std::printf("%d", i);
        p(sys.GetChTime()); p(rig.m_terrain_height); p(rig.m_terrain_offset);
        V(box.min); V(box.max);
        p(terrain->GetNumSPHParticles()); p(terrain->GetNumBoundaryBCEMarkers()); p(terrain->GetNumBCE(hub));
        p(hub->GetPos().z()); p(hub->GetPosDt().z());
        V(force.force); V(force.moment);
        V(reported.force); V(reported.moment);
        std::puts("");
        std::fflush(stdout);
    }
}
CPP
# Restrict the host shim to one compiler at a time.
sed 's/xargs -P "$(nproc)"/xargs -P 1/' "$root/src/tests/rust/sph-host-library.sh" > "$tmp/host.sh"
source "$tmp/host.sh"
sph_host_library "$tmp/sph"
# Enable CRM consistently for the rig and tire in this executable, even
# when the installed shared vehicle library was built without CRM support.
mkdir -p "$tmp/chrono_vehicle"
sed 's/^#undef CHRONO_CRM$/#define CHRONO_CRM/' "$build/chrono_vehicle/ChConfigVehicle.h" > "$tmp/chrono_vehicle/ChConfigVehicle.h"
vehicle="$root/src/chrono_vehicle"
rig_source="$vehicle/wheeled_vehicle/test_rig/ChWheelTestRig.cpp"
if [[ ${3:-} == --sensitivity ]]; then
    # Move the wheel and both joint frames together in a private copy.
    test "$(grep -Fc '3 * dim' "$rig_source")" = 3
    sed 's/3 \* dim/std::strtod(std::getenv("RIG_SENSITIVITY_Y"), nullptr)/g' "$rig_source" > "$tmp/wheel.cpp"
    rig_source="$tmp/wheel.cpp"
fi
"$compiler" -O1 -g0 -w -fno-access-control -I"$tmp" "${sph_host_flags[@]}" -I"$root/src/chrono/collision/bullet" \
    "$tmp/rig.cpp" "$vehicle/terrain/CRMTerrain.cpp" "$rig_source" \
    "$vehicle/wheeled_vehicle/tire/ChRigidTire.cpp" "$tmp/sph/libsphhost.a" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -lpthread -o "$tmp/rig"
RIG_SENSITIVITY_Y=0x1.3333333333334p-2 OMP_NUM_THREADS=1 "$tmp/rig" "$root/data" | grep -E '^[0-9]+,' > "$out/wheel-rig-crm.csv"
test "$(wc -l < "$out/wheel-rig-crm.csv")" = 9
if [[ ${3:-} == --sensitivity ]]; then
    for i in -2 -1 1 2; do
        y=$(python3 -c "import math; y=3*0.1; print((y+$i*math.ulp(y)).hex())")
        RIG_SENSITIVITY_Y="$y" OMP_NUM_THREADS=1 "$tmp/rig" "$root/data" | grep -E '^[0-9]+,' > "$tmp/$i.csv"
    done
    python3 - "$out/wheel-rig-crm.csv" "$tmp" <<'PY'
import csv, pathlib, sys
def rows(path):
    with open(path) as f:
        return {int(r[0]): list(map(float, r)) for r in csv.reader(f)}
base = rows(sys.argv[1])
controls = [rows(pathlib.Path(sys.argv[2]) / f"{i}.csv") for i in (-2, -1, 1, 2)]
for step, r in base.items():
    delta = [max(abs(c[step][j] - r[j]) for c in controls) for j in range(15, 21)]
    print(f"step {step}   max force {max(delta[:3]):.9g} N   max moment {max(delta[3:]):.9g} N m")
PY
fi
