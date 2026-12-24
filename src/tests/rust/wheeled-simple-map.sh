#!/usr/bin/env bash
# Usage: bash wheeled-simple-map.sh BUILD OUT (shared Chrono_core and Chrono_vehicle)
# The JSON Sedan (Sedan_Vehicle.json: double wishbones, rack and pinion, simple brakes, rear 2WD shaft driveline) with
# Sedan_EngineSimpleMap.json and Sedan_AutomaticTransmissionSimpleMap.json in a ChPowertrainAssembly, Sedan_TMeasyTire.json
# on every wheel and a flat RigidTerrain patch (friction 0.9f), stepped by WheeledVehicle::Synchronize and Advance in
# steps of 1 ms from rest at (0, 0, 0.5). The ChVehicle default solver (Barzilai-Borwein, 150 iterations).
# Driver inputs (time t in s, the sum of the steps): throttle 0 until 0.3 s, then (t - 0.3) / 2 up to 0.3, so that the tires roll at the upshift; from step
# B = S + 300, where S is the step whose Synchronize shifts from first to second gear, throttle 0 and braking 0.6;
# steering 0. The run ends at step B + 100. A first run finds S; the second prints.
# OUT/simple-map.csv, headerless, 17 significant digits:
#   kind 0, once: number of bodies, then per body (sys->GetBodies() order) mass, fixed flag, COM position xyz and COM
#     rotation e0..e3 after Initialize; number of shafts, then per shaft (sys->GetShafts() order) its inertia; the steps S and B.
#   kind 1, the state before the Synchronize of step k, for k in [300, 320], [S - 10, S + 11] and [B - 5, B + 16]: k, time, throttle, braking, GetCurrentGear, engine GetMotorSpeed and GetOutputMotorshaftTorque,
#     transmission GetOutputMotorshaftSpeed and GetOutputDriveshaftTorque, driveline GetOutputDriveshaftSpeed, then per
#     body the COM position (3), the COM rotation e0..e3 (4), the COM velocity (3) and the angular velocity in world axes
#     (3), then per shaft its angle and speed.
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
tmp=$(mktemp -d "${TMPDIR:-/tmp}/wheeled-simple-map.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/main.cpp" <<'CPP'
#include <algorithm>
#include <cstdio>
#include <string>
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/ChPowertrainAssembly.h"
#include "chrono_vehicle/terrain/RigidTerrain.h"
#include "chrono_vehicle/utils/ChVehicleUtilsJSON.h"
#include "chrono_vehicle/wheeled_vehicle/vehicle/WheeledVehicle.h"

using namespace chrono;
using namespace chrono::vehicle;

static bool printed(int k, int s, int b) {
    auto in = [k](int lo, int hi) { return k >= lo && k <= hi; };
    return in(300, 320) || in(s - 10, s + 11) || in(b - 5, b + 16);
}

// Returns the step whose Synchronize shifted from first to second gear.
static int run(bool print, int s) {
    WheeledVehicle vehicle(GetVehicleDataFile("sedan/vehicle/Sedan_Vehicle.json"), ChContactMethod::NSC);
    vehicle.Initialize(ChCoordsys<>(ChVector3d(0, 0, 0.5), QUNIT), 0);
    auto engine = ReadEngineJSON(GetVehicleDataFile("sedan/powertrain/Sedan_EngineSimpleMap.json"));
    auto transmission =
        ReadTransmissionJSON(GetVehicleDataFile("sedan/powertrain/Sedan_AutomaticTransmissionSimpleMap.json"));
    auto powertrain = chrono_types::make_shared<ChPowertrainAssembly>(engine, transmission);
    vehicle.InitializePowertrain(powertrain);
    for (auto& axle : vehicle.GetAxles())
        for (auto& wheel : axle->GetWheels()) {
            auto tire = ReadTireJSON(GetVehicleDataFile("sedan/tire/Sedan_TMeasyTire.json"));
            vehicle.InitializeTire(tire, wheel, VisualizationType::NONE);
        }
    auto sys = vehicle.GetSystem();
    RigidTerrain terrain(sys);
    auto mat = chrono_types::make_shared<ChContactMaterialNSC>();
    mat->SetFriction(0.9f);
    terrain.AddPatch(mat, ChCoordsys<>(ChVector3d(0, 0, 0), QUNIT), 400, 400);
    terrain.Initialize();

    const int b = print ? s + 300 : 1 << 30;
    if (print) {
        const auto& bodies = sys->GetBodies();
        std::printf("0,%zu", bodies.size());
        for (auto& body : bodies) {
            const auto& p = body->GetFrameCOMToAbs().GetPos();
            const auto& q = body->GetFrameCOMToAbs().GetRot();
            std::printf(",%.17g,%d,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g", body->GetMass(), body->IsFixed() ? 1 : 0,
                        p.x(), p.y(), p.z(), q.e0(), q.e1(), q.e2(), q.e3());
        }
        std::printf(",%zu", sys->GetShafts().size());
        for (auto& shaft : sys->GetShafts())
            std::printf(",%.17g", shaft->GetInertia());
        std::printf(",%d,%d\n", s, b);
    }
    const double step = 1e-3;
    int shift = -1;
    for (int k = 0; k <= (print ? b + 100 : 20000); k++) {
        double t = sys->GetChTime();
        DriverInputs in;
        in.m_throttle = k >= b ? 0 : std::min(0.3, std::max(0.0, (t - 0.3) / 2));
        in.m_braking = k >= b ? 0.6 : 0;
        in.m_steering = 0;
        in.m_clutch = 0;
        if (print && printed(k, s, b)) {
            std::printf("1,%d,%.17g,%.17g,%.17g,%d,%.17g,%.17g,%.17g,%.17g,%.17g", k, t, in.m_throttle, in.m_braking,
                        transmission->GetCurrentGear(), engine->GetMotorSpeed(), engine->GetOutputMotorshaftTorque(),
                        transmission->GetOutputMotorshaftSpeed(), transmission->GetOutputDriveshaftTorque(),
                        vehicle.GetDriveline()->GetOutputDriveshaftSpeed());
            for (auto& body : sys->GetBodies()) {
                const auto& f = body->GetFrameCOMToAbs();
                const auto& p = f.GetPos();
                const auto& q = f.GetRot();
                const auto& v = f.GetPosDt();
                auto w = f.GetAngVelParent();
                std::printf(",%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g", p.x(), p.y(),
                            p.z(), q.e0(), q.e1(), q.e2(), q.e3(), v.x(), v.y(), v.z(), w.x(), w.y(), w.z());
            }
            for (auto& shaft : sys->GetShafts())
                std::printf(",%.17g,%.17g", shaft->GetPos(), shaft->GetPosDt());
            std::printf("\n");
        }
        if (print && k == b + 100)
            break;
        int gear = transmission->GetCurrentGear();
        terrain.Synchronize(t);
        vehicle.Synchronize(t, in, terrain);
        if (shift < 0 && gear == 1 && transmission->GetCurrentGear() == 2)
            shift = k;
        if (!print && shift >= 0)
            return shift;
        terrain.Advance(step);
        vehicle.Advance(step);
    }
    return shift;
}

int main(int argc, char** argv) {
    SetVehicleDataPath(std::string(argv[1]) + "/data/vehicle/");
    int s = run(false, 0);
    if (s < 0)
        return 1;
    run(true, s);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O1 -DNDEBUG -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" \
    -isystem "$eigen" "$tmp/main.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$tmp/run"
"$tmp/run" "$repo" | grep -v '^Loaded' > "$out/simple-map.csv"
