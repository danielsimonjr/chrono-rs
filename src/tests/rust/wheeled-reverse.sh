#!/usr/bin/env bash
# Usage: bash wheeled-reverse.sh BUILD OUT (shared Chrono_core and Chrono_vehicle)
# The JSON HMMWV of wheeled-sync.sh (HMMWV_Vehicle_4WD.json, HMMWV_EngineShafts.json and
# HMMWV_AutomaticTransmissionShafts.json in a ChPowertrainAssembly, HMMWV_TMeasyTire.json, a flat RigidTerrain patch,
# the ChVehicle default solver) stepped by WheeledVehicle::Synchronize and Advance in steps of 1 ms from rest at
# (0, 0, 0.5) for 2 s, with the drive mode of the automatic transmission changed between steps (time t in s, read
# as ChSystem::GetChTime gives it):
#   until 0.3 s settle without throttle; at the first step with t >= 0.3 SetDriveMode(REVERSE) and throttle 0.5;
#   at the first step with t >= 1.2 SetDriveMode(FORWARD), throttle 0.5.
# The drive mode is set before Synchronize, so that the following Synchronize calls must keep it.
# OUT/reverse.csv, headerless, 17 significant digits, one row every 20 steps and at step 0:
#   step, time, chassis reference position xyz, GetSpeed, spindle omegas FL FR RL RR, gear, transmission motorshaft
#   speed, driveline driveshaft speed, powertrain output torque.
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
    auto automatic = transmission->asAutomatic();
    const double step = 1e-3;
    int phase = 0;
    for (int i = 0; i <= 2000; i++) {
        double t = sys->GetChTime();
        if (i % 20 == 0) {
            const auto& ref = vehicle.GetChassisBody()->GetFrameRefToAbs();
            std::printf("%d,%.17g,%.17g,%.17g,%.17g,%.17g", i, t, ref.GetPos().x(), ref.GetPos().y(), ref.GetPos().z(),
                        vehicle.GetSpeed());
            for (int a = 0; a < 2; a++)
                for (auto side : {LEFT, RIGHT})
                    std::printf(",%.17g", vehicle.GetSpindleOmega(a, side));
            std::printf(",%d,%.17g,%.17g,%.17g\n", transmission->GetCurrentGear(),
                        transmission->GetOutputMotorshaftSpeed(), vehicle.GetDriveline()->GetOutputDriveshaftSpeed(),
                        powertrain->GetOutputTorque());
        }
        if (i == 2000)
            break;
        if (phase == 0 && t >= 0.3) {
            automatic->SetDriveMode(ChAutomaticTransmission::DriveMode::REVERSE);
            phase = 1;
        } else if (phase == 1 && t >= 1.2) {
            automatic->SetDriveMode(ChAutomaticTransmission::DriveMode::FORWARD);
            phase = 2;
        }
        DriverInputs in;
        in.m_throttle = phase == 0 ? 0 : 0.5;
        in.m_steering = 0;
        in.m_braking = 0;
        in.m_clutch = 0;
        terrain.Synchronize(t);
        vehicle.Synchronize(t, in, terrain);
        terrain.Advance(step);
        vehicle.Advance(step);
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O1 -DNDEBUG -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" \
    -isystem "$eigen" "$tmp/main.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$tmp/reverse"
"$tmp/reverse" "$repo" | grep -v '^Loaded' > "$out/reverse.csv"
