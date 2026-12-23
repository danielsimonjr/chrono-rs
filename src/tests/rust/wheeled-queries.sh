#!/usr/bin/env bash
# Usage: bash wheeled-queries.sh BUILD OUT (shared Chrono_core and Chrono_vehicle)
# The spindle and steering queries of ChWheeledVehicle on the JSON HMMWV of wheeled-sync.sh (4WD shaft driveline,
# simple brakes, shaft engine and automatic transmission, TMeasy tires, flat RigidTerrain with friction 0.9f),
# stepped by Synchronize and Advance for 0.25 s in steps of 1 ms from (0, 0, 0.5) at 5 m/s, with
# EnableBrakeLocking(true). ChVehicle::Initialize gives the speed to the chassis body alone; here every vehicle body
# starts with it, as in the Rust installation. Driver inputs (time t in s): steering 0.5 t / 0.1 up to 0.5, throttle 0, braking 1 from
# 0.1 s to 0.18 s and 0 otherwise. Barzilai-Borwein with 2000 iterations.
# OUT/queries.csv, headerless, 17 significant digits. The first row: GetNumberAxles, GetWheelbase. Then one row
# every 10 steps, before Synchronize: step, GetChTime, chassis reference rotation e0..e3, then for the spindles front
# left, front right, rear left, rear right: GetSpindlePos, GetSpindleRot, GetSpindleLinVel, GetSpindleAngVel,
# GetSpindleOmega, GetSteeringAngle.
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
tmp=$(mktemp -d "${TMPDIR:-/tmp}/wheeled-queries.XXXXXXXX")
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

int main(int argc, char** argv) {
    SetVehicleDataPath(std::string(argv[1]) + "/data/vehicle/");
    WheeledVehicle vehicle(GetVehicleDataFile("hmmwv/vehicle/HMMWV_Vehicle_4WD.json"), ChContactMethod::NSC);
    vehicle.Initialize(ChCoordsys<>(ChVector3d(0, 0, 0.5), QUNIT), 5);
    for (auto& body : vehicle.GetBodyList())
        body->SetPosDt(ChVector3d(5, 0, 0));
    auto engine = ReadEngineJSON(GetVehicleDataFile("hmmwv/powertrain/HMMWV_EngineShafts.json"));
    auto transmission = ReadTransmissionJSON(GetVehicleDataFile("hmmwv/powertrain/HMMWV_AutomaticTransmissionShafts.json"));
    vehicle.InitializePowertrain(chrono_types::make_shared<ChPowertrainAssembly>(engine, transmission));
    for (auto& axle : vehicle.GetAxles())
        for (auto& wheel : axle->GetWheels()) {
            auto tire = ReadTireJSON(GetVehicleDataFile("hmmwv/tire/HMMWV_TMeasyTire.json"));
            vehicle.InitializeTire(tire, wheel, VisualizationType::NONE);
        }
    vehicle.EnableBrakeLocking(true);
    vehicle.GetSystem()->GetSolver()->AsIterative()->SetMaxIterations(2000);
    RigidTerrain terrain(vehicle.GetSystem());
    auto mat = chrono_types::make_shared<ChContactMaterialNSC>();
    mat->SetFriction(0.9f);
    terrain.AddPatch(mat, ChCoordsys<>(ChVector3d(0, 0, 0), QUNIT), 200, 200);
    terrain.Initialize();
    std::printf("%d,%.17g\n", (int)vehicle.GetNumberAxles(), vehicle.GetWheelbase());
    auto print = [](const auto& v, int n) {
        for (int k = 0; k < n; k++)
            std::printf(",%.17g", v[k]);
    };
    const double step = 1e-3;
    for (int i = 0; i <= 250; i++) {
        double t = vehicle.GetChTime();
        if (i % 10 == 0) {
            std::printf("%d,%.17g", i, t);
            print(vehicle.GetChassisBody()->GetFrameRefToAbs().GetRot(), 4);
            for (int a = 0; a < 2; a++)
                for (auto side : {LEFT, RIGHT}) {
                    print(vehicle.GetSpindlePos(a, side), 3);
                    print(vehicle.GetSpindleRot(a, side), 4);
                    print(vehicle.GetSpindleLinVel(a, side), 3);
                    print(vehicle.GetSpindleAngVel(a, side), 3);
                    std::printf(",%.17g,%.17g", vehicle.GetSpindleOmega(a, side), vehicle.GetSteeringAngle(a, side));
                }
            std::printf("\n");
        }
        DriverInputs in;
        in.m_throttle = 0;
        in.m_steering = std::min(0.5, 5 * t);
        in.m_braking = t > 0.0995 && t < 0.1795 ? 1 : 0;
        in.m_clutch = 0;
        terrain.Synchronize(t);
        vehicle.Synchronize(t, in, terrain);
        terrain.Advance(step);
        vehicle.Advance(step);
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O1 -DNDEBUG -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" \
    -isystem "$eigen" "$tmp/main.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$tmp/queries"
"$tmp/queries" "$repo" | grep -v '^Loaded' > "$out/queries.csv"
