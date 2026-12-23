#!/usr/bin/env bash
# Usage: bash wheeled-chassis-loads.sh BUILD OUT (shared Chrono_core and Chrono_vehicle)
# ChChassis::SetAerodynamicDrag and AddExternalForceTorque on the JSON HMMWV of wheeled-sync.sh (HMMWV_Vehicle_4WD.json,
# HMMWV_EngineShafts.json and HMMWV_AutomaticTransmissionShafts.json in a ChPowertrainAssembly, HMMWV_TMeasyTire.json,
# a flat RigidTerrain patch, the ChVehicle default solver), stepped by WheeledVehicle::Synchronize and Advance in steps
# of 1 ms from rest at (0, 0, 0.5) for 1.7 s with throttle 0.5, before the first upshift (time t in s, read as ChSystem::GetChTime gives it).
# ChChassis::Synchronize evaluates the loads at each vehicle synchronization; they act during the following step.
#   variant 0: SetAerodynamicDrag(60, 5, 1.2), an exaggerated drag of 180 N s^2/m^2.
#   variant 1: SetAerodynamicDrag(60, 5, 1.2) twice, which adds two drag loads, and one ExternalForceTorque that
#     returns, in the chassis COM frame, the force (0, 6000 sin(2 pi t), -500 t) N at the point (1, 0, 0.3) m and the
#     torque (0, 0, 400 cos(pi t)) N m.
#   variant 2: no load.
# OUT/loads.csv, headerless, 17 significant digits, one row every 20 steps and at step 0:
#   variant, step, time, chassis reference position xyz, GetSpeed, chassis yaw rate (body Z angular speed), spindle
#   omegas FL FR RL RR, gear.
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

class TestLoad : public ChChassis::ExternalForceTorque {
  public:
    TestLoad() : ExternalForceTorque("test") {}
    virtual void Update(double time, const ChChassis& chassis, ChVector3d& force, ChVector3d& point,
                        ChVector3d& torque) override {
        force = ChVector3d(0, 6000 * std::sin(CH_2PI * time), -500 * time);
        point = ChVector3d(1, 0, 0.3);
        torque = ChVector3d(0, 0, 400 * std::cos(CH_PI * time));
    }
};

static void Run(int variant) {
    WheeledVehicle vehicle(GetVehicleDataFile("hmmwv/vehicle/HMMWV_Vehicle_4WD.json"), ChContactMethod::NSC);
    vehicle.Initialize(ChCoordsys<>(ChVector3d(0, 0, 0.5), QUNIT), 0);
    auto engine = ReadEngineJSON(GetVehicleDataFile("hmmwv/powertrain/HMMWV_EngineShafts.json"));
    auto transmission = ReadTransmissionJSON(GetVehicleDataFile("hmmwv/powertrain/HMMWV_AutomaticTransmissionShafts.json"));
    auto powertrain = chrono_types::make_shared<ChPowertrainAssembly>(engine, transmission);
    vehicle.InitializePowertrain(powertrain);
    if (variant < 2)
        vehicle.GetChassis()->SetAerodynamicDrag(60, 5, 1.2);
    if (variant == 1) {
        vehicle.GetChassis()->SetAerodynamicDrag(60, 5, 1.2);
        vehicle.GetChassis()->AddExternalForceTorque(chrono_types::make_shared<TestLoad>());
    }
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
    for (int i = 0; i <= 1700; i++) {
        double t = sys->GetChTime();
        if (i % 20 == 0) {
            const auto& ref = vehicle.GetChassisBody()->GetFrameRefToAbs();
            std::printf("%d,%d,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g", variant, i, t, ref.GetPos().x(), ref.GetPos().y(),
                        ref.GetPos().z(), vehicle.GetSpeed(), vehicle.GetChassisBody()->GetAngVelLocal().z());
            for (int a = 0; a < 2; a++)
                for (auto side : {LEFT, RIGHT})
                    std::printf(",%.17g", vehicle.GetSpindleOmega(a, side));
            std::printf(",%d\n", transmission->GetCurrentGear());
        }
        if (i == 1700)
            break;
        DriverInputs in;
        in.m_throttle = 0.5;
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
    Run(0);
    Run(1);
    Run(2);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O1 -DNDEBUG -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" \
    -isystem "$eigen" "$tmp/main.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$tmp/loads"
"$tmp/loads" "$repo" | grep -v '^Loaded' > "$out/loads.csv"
