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
# 2000 iterations, which separates modelling differences from solver noise.
# OUT/sync.csv, headerless, 17 significant digits, one row every 20 steps and at step 0 (after Initialize, before the
# first Synchronize):
#   variant, step, time, chassis reference position xyz, rotation e0..e3, GetSpeed, spindle omegas FL FR RL RR,
#   gear, engine motorshaft speed, transmission motorshaft speed, driveline driveshaft speed,
#   powertrain output torque, vehicle mass, last step whose Advance changed the gear (-1 before any shift).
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
cat > "$tmp/main.cpp" <<'CPP'
#include <cmath>
#include <cstdio>
#include <string>
#include "chrono/solver/ChIterativeSolver.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/ChPowertrainAssembly.h"
#include "chrono_vehicle/powertrain/ChEngineShafts.h"
#include "chrono_vehicle/powertrain/ChAutomaticTransmissionShafts.h"
#include "chrono_vehicle/terrain/RigidTerrain.h"
#include "chrono_vehicle/utils/ChVehicleUtilsJSON.h"
#include "chrono_vehicle/wheeled_vehicle/vehicle/WheeledVehicle.h"

using namespace chrono;
using namespace chrono::vehicle;

static void run(int variant) {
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
    if (variant == 1) {
        sys->GetSolver()->AsIterative()->SetMaxIterations(2000);
    }
    RigidTerrain terrain(sys);
    auto mat = chrono_types::make_shared<ChContactMaterialNSC>();
    mat->SetFriction(0.9f);
    terrain.AddPatch(mat, ChCoordsys<>(ChVector3d(0, 0, 0), QUNIT), 200, 200);
    terrain.Initialize();

    auto shafts = std::dynamic_pointer_cast<ChAutomaticTransmissionShafts>(transmission);
    auto engine_shafts = std::dynamic_pointer_cast<ChEngineShafts>(engine);
    const double step = 1e-3;
    int shift = -1;
    for (int i = 0; i <= 2600; i++) {
        double t = sys->GetChTime();
        if (i % 20 == 0) {
            const auto& ref = vehicle.GetChassisBody()->GetFrameRefToAbs();
            std::printf("%d,%d,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g", variant, i, t,
                        ref.GetPos().x(), ref.GetPos().y(), ref.GetPos().z(), ref.GetRot().e0(), ref.GetRot().e1(),
                        ref.GetRot().e2(), ref.GetRot().e3(), vehicle.GetSpeed());
            for (int a = 0; a < 2; a++)
                for (auto side : {LEFT, RIGHT})
                    std::printf(",%.17g", vehicle.GetSpindleOmega(a, side));
            std::printf(",%d,%.17g,%.17g,%.17g,%.17g,%.17g,%d\n", transmission->GetCurrentGear(),
                        engine->GetMotorSpeed(), transmission->GetOutputMotorshaftSpeed(),
                        vehicle.GetDriveline()->GetOutputDriveshaftSpeed(), powertrain->GetOutputTorque(),
                        vehicle.GetMass(), shift);
        }
        if (i == 2600)
            break;
        DriverInputs in;
        in.m_throttle = t < 0.2 ? 0 : (t < 2.2 ? std::min(1.0, (t - 0.2) / 0.3) : 0);
        in.m_steering = (t > 0.4 && t < 1.65) ? 0.6 * std::sin(CH_2PI * (t - 0.4)) : 0;
        in.m_braking = t < 2.3 ? 0 : 0.8;
        in.m_clutch = 0;
        int gear = transmission->GetCurrentGear();
        terrain.Synchronize(t);
        vehicle.Synchronize(t, in, terrain);
        terrain.Advance(step);
        vehicle.Advance(step);
        if (transmission->GetCurrentGear() != gear)
            shift = i;
    }
}

int main(int argc, char** argv) {
    SetVehicleDataPath(std::string(argv[1]) + "/data/vehicle/");
    run(0);
    run(1);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O1 -DNDEBUG -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" \
    -isystem "$eigen" "$tmp/main.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$tmp/sync"
"$tmp/sync" "$repo" | grep -v '^Loaded' > "$out/sync.csv"
