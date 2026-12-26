#!/usr/bin/env bash
# Usage: bash wheeled-difflock.sh BUILD OUT (shared Chrono_core and Chrono_vehicle)
# ChWheeledVehicle::LockAxleDifferential, LockCentralDifferential and DisconnectDriveline on the JSON HMMWV of
# wheeled-sync.sh (HMMWV_Vehicle_4WD.json, ChShaftsDriveline4WD, HMMWV_EngineShafts.json and
# HMMWV_AutomaticTransmissionShafts.json in a ChPowertrainAssembly, HMMWV_TMeasyTire.json, a flat RigidTerrain patch,
# the ChSolverBB of the ChVehicle default with 4096 iterations in place of 150: with 150 it stops unconverged, and a run
# of 2 s from a steering link moved by 1e-11 m ends 3 m away), stepped by WheeledVehicle::Synchronize and Advance in
# steps of 1 ms from rest at (0, 0, 0.5) for 0.6 s with throttle 0.5 and, from 0.1 s, a steering ramp of 2.5/s up to 0.5
# (time t in s, read as ChSystem::GetChTime gives it). At the first step with t >= each time:
#   variant 0: 0.2 s LockAxleDifferential(1, true); 0.3 s LockCentralDifferential(0, true);
#     0.4 s LockAxleDifferential(-1, true); 0.5 s LockAxleDifferential(-1, false) and LockCentralDifferential(0, false).
#   variant 1: 0.2 s DisconnectDriveline(); 0.3 s LockAxleDifferential(-1, true), which the disabled axle clutches
#     ignore; 0.4 s LockCentralDifferential(0, true), which Disconnect leaves enabled.
# OUT/difflock.csv, headerless, 17 significant digits, one row every 6 steps and at step 0:
#   variant, step, time, chassis reference position xyz, GetSpeed, spindle omegas FL FR RL RR, transmission
#   motorshaft speed, driveline driveshaft speed.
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
#include <algorithm>
#include <cstdio>
#include <string>
#include "chrono/solver/ChIterativeSolver.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/ChPowertrainAssembly.h"
#include "chrono_vehicle/terrain/RigidTerrain.h"
#include "chrono_vehicle/utils/ChVehicleUtilsJSON.h"
#include "chrono_vehicle/wheeled_vehicle/vehicle/WheeledVehicle.h"

using namespace chrono;
using namespace chrono::vehicle;

static void Run(int variant) {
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
    sys->GetSolver()->AsIterative()->SetMaxIterations(4096);
    RigidTerrain terrain(sys);
    auto mat = chrono_types::make_shared<ChContactMaterialNSC>();
    mat->SetFriction(0.9f);
    terrain.AddPatch(mat, ChCoordsys<>(ChVector3d(0, 0, 0), QUNIT), 200, 200);
    terrain.Initialize();
    const double step = 1e-3;
    const double times[4] = {0.2, 0.3, 0.4, 0.5};
    int phase = 0;
    for (int i = 0; i <= 600; i++) {
        double t = sys->GetChTime();
        if (i % 6 == 0) {
            const auto& ref = vehicle.GetChassisBody()->GetFrameRefToAbs();
            std::printf("%d,%d,%.17g,%.17g,%.17g,%.17g,%.17g", variant, i, t, ref.GetPos().x(), ref.GetPos().y(),
                        ref.GetPos().z(), vehicle.GetSpeed());
            for (int a = 0; a < 2; a++)
                for (auto side : {LEFT, RIGHT})
                    std::printf(",%.17g", vehicle.GetSpindleOmega(a, side));
            std::printf(",%.17g,%.17g\n", transmission->GetOutputMotorshaftSpeed(),
                        vehicle.GetDriveline()->GetOutputDriveshaftSpeed());
        }
        if (i == 600)
            break;
        if (phase < 4 && t >= times[phase]) {
            if (variant == 0) {
                switch (phase) {
                    case 0: vehicle.LockAxleDifferential(1, true); break;
                    case 1: vehicle.LockCentralDifferential(0, true); break;
                    case 2: vehicle.LockAxleDifferential(-1, true); break;
                    case 3:
                        vehicle.LockAxleDifferential(-1, false);
                        vehicle.LockCentralDifferential(0, false);
                        break;
                }
            } else {
                switch (phase) {
                    case 0: vehicle.DisconnectDriveline(); break;
                    case 1: vehicle.LockAxleDifferential(-1, true); break;
                    case 2: vehicle.LockCentralDifferential(0, true); break;
                }
            }
            phase++;
        }
        DriverInputs in;
        in.m_throttle = 0.5;
        in.m_steering = t >= 0.1 ? std::min(0.5, 2.5 * (t - 0.1)) : 0;
        in.m_braking = 0;
        in.m_clutch = 0;
        terrain.Synchronize(t);
        vehicle.Synchronize(t, in, terrain);
        terrain.Advance(step);
        vehicle.Advance(step);
    }
}

int main(int argc, char** argv) {
    SetVehicleDataPath(std::string(argv[1]) + "/data/vehicle/");
    Run(0);
    Run(1);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O1 -DNDEBUG -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" \
    -isystem "$eigen" "$tmp/main.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$tmp/difflock"
"$tmp/difflock" "$repo" | grep -v '^Loaded' > "$out/difflock.csv"
