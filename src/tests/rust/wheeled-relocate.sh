#!/usr/bin/env bash
# Usage: bash wheeled-relocate.sh BUILD OUT (shared Chrono_core and Chrono_vehicle)
# ChVehicle::Relocate on the JSON HMMWV of wheeled-sync.sh (HMMWV_Vehicle_4WD.json, HMMWV_EngineShafts.json and
# HMMWV_AutomaticTransmissionShafts.json in a ChPowertrainAssembly, HMMWV_TMeasyTire.json, a flat RigidTerrain patch,
# the ChVehicle default solver), stepped by WheeledVehicle::Synchronize and Advance in steps of 1 ms from rest at
# (0, 0, 0.5) for 1.5 s with throttle 0.5 and steering 0.3 from 0.3 s (time t in s, read as ChSystem::GetChTime gives
# it). At the first step with t >= 0.8, before Synchronize, Relocate((10, -5), 1) puts the reference frame at x 10 m,
# y -5 m with yaw 1 rad and turns every vehicle body and its velocities with it.
# The solver takes 4096 sweeps from 0.3 s to 0.4 s, where the steering jumps, and its default of 150 otherwise.
# OUT/relocate.csv, headerless, 17 significant digits, one row every 20 steps, at step 0 and right after the
# relocation (step -1):
#   step, time, chassis reference position xyz, reference quaternion e0 e1 e2 e3, GetSpeed, spindle omegas FL FR RL
#   RR, chassis COM velocity xyz in world axes.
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
tmp=$(mktemp -d "${TMPDIR:-/tmp}/wheeled-reverse.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/main.cpp" <<'CPP'
#include <cstdio>
#include <string>
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/ChPowertrainAssembly.h"
#include "chrono_vehicle/terrain/RigidTerrain.h"
#include "chrono_vehicle/utils/ChVehicleUtilsJSON.h"
#include "chrono_vehicle/wheeled_vehicle/vehicle/WheeledVehicle.h"

using namespace chrono;
using namespace chrono::vehicle;

int main(int argc, char** argv) {
    SetVehicleDataPath(std::string(argv[1]) + "/data/vehicle/");
    WheeledVehicle vehicle(GetVehicleDataFile("hmmwv/vehicle/HMMWV_Vehicle_4WD.json"), ChContactMethod::NSC);
    vehicle.Initialize(ChCoordsys<>(ChVector3d(0, 0, 0.5), QUNIT), 0);
    auto engine = ReadEngineJSON(GetVehicleDataFile("hmmwv/powertrain/HMMWV_EngineShafts.json"));
    auto transmission = ReadTransmissionJSON(GetVehicleDataFile("hmmwv/powertrain/HMMWV_AutomaticTransmissionShafts.json"));
    auto powertrain = chrono_types::make_shared<ChPowertrainAssembly>(engine, transmission);
    vehicle.InitializePowertrain(powertrain);
    for (auto& axle : vehicle.GetAxles())
        for (auto& wheel : axle->GetWheels()) {
            auto tire = ReadTireJSON(GetVehicleDataFile("hmmwv/tire/HMMWV_TMeasyTire.json"));
            vehicle.InitializeTire(tire, wheel, VisualizationType::NONE);
        }
    auto sys = vehicle.GetSystem();
    RigidTerrain terrain(sys);
    auto mat = chrono_types::make_shared<ChContactMaterialNSC>();
    mat->SetFriction(0.9f);
    terrain.AddPatch(mat, ChCoordsys<>(ChVector3d(0, 0, 0), QUNIT), 200, 200);
    terrain.Initialize();
    const double step = 1e-3;
    bool moved = false;
    auto print = [&](int i, double t) {
        const auto& ref = vehicle.GetChassisBody()->GetFrameRefToAbs();
        const auto& q = ref.GetRot();
        std::printf("%d,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g", i, t, ref.GetPos().x(), ref.GetPos().y(),
                    ref.GetPos().z(), q.e0(), q.e1(), q.e2(), q.e3(), vehicle.GetSpeed());
        for (int a = 0; a < 2; a++)
            for (auto side : {LEFT, RIGHT})
                std::printf(",%.17g", vehicle.GetSpindleOmega(a, side));
        const auto& v = vehicle.GetChassisBody()->GetPosDt();
        std::printf(",%.17g,%.17g,%.17g\n", v.x(), v.y(), v.z());
    };
    for (int i = 0; i <= 1500; i++) {
        double t = sys->GetChTime();
        if (i % 20 == 0)
            print(i, t);
        if (i == 1500)
            break;
        if (!moved && t >= 0.8) {
            vehicle.Relocate(ChVector2d(10, -5), 1);
            moved = true;
            print(-1, t);
        }
        DriverInputs in;
        in.m_throttle = 0.5;
        in.m_steering = t >= 0.3 ? 0.3 : 0;
        in.m_braking = 0;
        in.m_clutch = 0;
        // The steering jump needs more sweeps than the 150 of the ChVehicle solver.
        sys->GetSolver()->AsIterative()->SetMaxIterations(t >= 0.3 && t < 0.4 ? 4096 : 150);
        terrain.Synchronize(t);
        vehicle.Synchronize(t, in, terrain);
        terrain.Advance(step);
        vehicle.Advance(step);
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O1 -DNDEBUG -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" \
    -isystem "$eigen" "$tmp/main.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$tmp/relocate"
"$tmp/relocate" "$repo" | grep -v '^Loaded' > "$out/relocate.csv"
