#!/usr/bin/env bash
# Usage: bash wheeled-parking.sh BUILD OUT (shared Chrono_core and Chrono_vehicle)
# ChWheeledVehicle::ApplyParkingBrake on the JSON HMMWV of wheeled-sync.sh (HMMWV_Vehicle_4WD.json) with the rear
# suspension file replaced by HMMWV_ThreeLinkIRS.json, which is not steerable (ChThreeLinkIRS::IsSteerable), so the
# brake locks the two rear spindle revolutes (ChLinkLockRevolute::Lock); the front ChDoubleWishbone is steerable and
# stays free. HMMWV_EngineShafts.json and HMMWV_AutomaticTransmissionShafts.json in a ChPowertrainAssembly,
# HMMWV_TMeasyTire.json, a flat RigidTerrain patch, the ChVehicle default solver, WheeledVehicle::Synchronize and
# Advance in steps of 1 ms from rest at (0, 0, 0.5) (time t in s, read as ChSystem::GetChTime gives it):
#   variant 0, 2.4 s: throttle 0.5 until 1 s; at the first step with t >= 1 ApplyParkingBrake(true) and throttle 0;
#     at the first step with t >= 1.8 ApplyParkingBrake(false).
#   variant 1, 2 s, gravity (-0.98, 0, -9.76) m/s^2 as on a slope: ApplyParkingBrake(true) before the first step,
#     no throttle; at the first step with t >= 1.2 ApplyParkingBrake(false), and the vehicle rolls back.
# OUT/parking.csv, headerless, 17 significant digits, one row every 20 steps and at step 0:
#   variant, step, time, chassis reference position xyz, GetSpeed, spindle omegas FL FR RL RR, rear spindle rotation
#   angles L R since step 0 about the spindle axis relative to the trailing arm (rad, wrapped to (-pi, pi]),
#   ParkingBrake.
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
tmp=$(mktemp -d "${TMPDIR:-/tmp}/wheeled-parking.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/main.cpp" <<'CPP'
#include <cmath>
#include <cstdio>
#include <string>
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/ChPowertrainAssembly.h"
#include "chrono_vehicle/terrain/RigidTerrain.h"
#include "chrono_vehicle/utils/ChVehicleUtilsJSON.h"
#include "chrono_vehicle/wheeled_vehicle/vehicle/WheeledVehicle.h"

using namespace chrono;
using namespace chrono::vehicle;

// Orientation of the spindle relative to the arm that carries it.
static ChQuaterniond Relative(const std::shared_ptr<ChBody>& spindle, const std::shared_ptr<ChBody>& arm) {
    return arm->GetRot().GetConjugate() * spindle->GetRot();
}

// Rotation since `start` about the spindle axis (spindle frame Y), wrapped to (-pi, pi].
static double SpinAngle(const ChQuaterniond& start, const ChQuaterniond& now) {
    ChQuaterniond d = start.GetConjugate() * now;
    return std::remainder(2 * std::atan2(d.e2(), d.e0()), 2 * CH_PI);
}

static void Run(const std::string& file, int variant) {
    WheeledVehicle vehicle(file, ChContactMethod::NSC);
    if (variant == 1)
        vehicle.GetSystem()->SetGravitationalAcceleration(ChVector3d(-0.98, 0, -9.76));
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
    auto rear = vehicle.GetSuspension(1);
    const double step = 1e-3;
    int phase = 0;
    if (variant == 1) {
        vehicle.ApplyParkingBrake(true);
        phase = 1;
    }
    ChQuaterniond start[2] = {Relative(rear->GetSpindle(LEFT), rear->GetAntirollBody(LEFT)),
                              Relative(rear->GetSpindle(RIGHT), rear->GetAntirollBody(RIGHT))};
    const int steps = variant == 0 ? 2400 : 2000;
    for (int i = 0; i <= steps; i++) {
        double t = sys->GetChTime();
        if (i % 20 == 0) {
            const auto& ref = vehicle.GetChassisBody()->GetFrameRefToAbs();
            std::printf("%d,%d,%.17g,%.17g,%.17g,%.17g,%.17g", variant, i, t, ref.GetPos().x(), ref.GetPos().y(),
                        ref.GetPos().z(), vehicle.GetSpeed());
            for (int a = 0; a < 2; a++)
                for (auto side : {LEFT, RIGHT})
                    std::printf(",%.17g", vehicle.GetSpindleOmega(a, side));
            for (auto side : {LEFT, RIGHT})
                std::printf(",%.17g", SpinAngle(start[side], Relative(rear->GetSpindle(side), rear->GetAntirollBody(side))));
            std::printf(",%d\n", vehicle.ParkingBrake() ? 1 : 0);
        }
        if (i == steps)
            break;
        if (phase == 0 && t >= 1) {
            vehicle.ApplyParkingBrake(true);
            phase = 1;
        } else if (phase == 1 && t >= (variant == 0 ? 1.8 : 1.2)) {
            vehicle.ApplyParkingBrake(false);
            phase = 2;
        }
        DriverInputs in;
        in.m_throttle = variant == 0 && phase == 0 ? 0.5 : 0;
        in.m_steering = 0;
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
    Run(argv[2], 0);
    Run(argv[2], 1);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O1 -DNDEBUG -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" \
    -isystem "$eigen" "$tmp/main.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$tmp/parking"
sed 's|hmmwv/suspension/HMMWV_DoubleWishboneRear.json|hmmwv/suspension/HMMWV_ThreeLinkIRS.json|' \
    "$repo/data/vehicle/hmmwv/vehicle/HMMWV_Vehicle_4WD.json" > "$tmp/vehicle.json"
"$tmp/parking" "$repo" "$tmp/vehicle.json" | grep -v '^Loaded' > "$out/parking.csv"
