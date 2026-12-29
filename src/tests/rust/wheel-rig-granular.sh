#!/usr/bin/env bash
# ChWheelTestRig with a rigid HMMWV cylinder on a moving SMC granular patch.
# Output: layer count, step, particle count, rear/front/left/right/bottom,
# hub height, first particle position and velocity, wheel force and moment.
set -euo pipefail
build=$(realpath "${1:?Provide the shared Chrono build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/rig.cpp" <<'CPP'
#include <cstdio>
#include <iostream>
#include <memory>
#include <string>
#include "chrono/core/ChDataPath.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/utils/ChVehicleUtilsJSON.h"
#include "chrono_vehicle/terrain/GranularTerrain.h"
#include "chrono_vehicle/wheeled_vehicle/test_rig/ChWheelTestRig.h"
using namespace chrono;
using namespace chrono::vehicle;
using Rig = ChWheelTestRig;
static void p(double v) { std::printf(",%.17g", v); }
static void V(const ChVector3d& v) { p(v.x()); p(v.y()); p(v.z()); }

static void sample(int layers) {
    ChSystemSMC sys;
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    sys.SetSolver(std::make_shared<ChSolverSparseQR>());
    auto wheel = ReadWheelJSON(GetVehicleDataFile("hmmwv/wheel/HMMWV_Wheel.json"));
    auto tire = ReadTireJSON(GetVehicleDataFile("hmmwv/tire/HMMWV_RigidTire.json"));
    Rig rig(sys, wheel, tire);
    rig.SetStepsize(1e-4);
    rig.SetNormalLoad(3500);
    rig.SetTerrainGranular({1.6, 0.35, 0.1 * (layers - 1)}, 0.05, 2000, 0.75, 10, 1e6);
    rig.Initialize(Rig::Mode::SUSPEND);
    auto terrain = std::dynamic_pointer_cast<GranularTerrain>(rig.GetTerrain());
    auto n = terrain->GetNumParticles();
    auto particle = sys.GetBodies().at(sys.GetBodies().size() - n);
    for (int i = 0; i <= 4; ++i) {
        if (i)
            rig.Advance(1e-4);
        std::printf("%d,%d,%u", layers, i, n);
        p(terrain->GetPatchRear()); p(terrain->GetPatchFront());
        p(terrain->GetPatchLeft()); p(terrain->GetPatchRight()); p(terrain->GetPatchBottom());
        p(rig.GetWheelPos().z()); V(particle->GetPos()); V(particle->GetPosDt());
        auto force = rig.m_wheel_assembly->ReportForces(*terrain);
        V(force.force); V(force.moment);
        std::printf("\n");
    }
}

int main(int argc, char** argv) {
    SetChronoDataPath(std::string(argv[1]) + "/");
    SetVehicleDataPath(std::string(argv[1]) + "/vehicle/");
    std::cout.setstate(std::ios_base::failbit);
    sample(1);
    sample(2);
}
CPP
mkdir -p "$out/chrono_vehicle"
sed '/^@CHRONO_/d' "$root/src/chrono_vehicle/ChConfigVehicle.h.in" > "$out/chrono_vehicle/ChConfigVehicle.h"
"${CXX:-$compiler}" -std=c++17 -O1 -g0 -DNDEBUG -fno-access-control \
    -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" -I"$out" \
    -isystem "$eigen" "$out/rig.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$out/rig"
"$out/rig" "$root/data" > "$out/wheel-rig-granular.csv"
