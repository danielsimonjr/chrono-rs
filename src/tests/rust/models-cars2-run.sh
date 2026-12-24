#!/usr/bin/env bash
# Usage: bash models-cars2-run.sh BUILD OUT
# Steps compiled wrapper classes of chrono_models/vehicle with a simple engine and transmission
# (EngineModelType::SIMPLE_MAP, TransmissionModelType::AUTOMATIC_SIMPLE_MAP: ChEngineSimpleMap and
# ChAutomaticTransmissionSimpleMap in a ChPowertrainAssembly, no shafts) with the wrapper's Synchronize and Advance on
# a flat RigidTerrain patch (friction 0.9f) in steps of 1 ms.
# Variant 0: hmmwv::HMMWV_Full with its other defaults (NSC, AWD, simple brakes, Pitman arm) and TireModelType::TMEASY,
# SetInitPosition (0, 0, 0.5), Initialize. Variant 1: the same with hmmwv::HMMWV_Reduced (rack-pinion steering,
# reduced double wishbones).
# Driver inputs (time t in s, ChSystem::GetChTime): throttle 0 until 0.2 s, then (t - 0.2) / 0.3 up to 1;
# steering 0.6 sin(2 pi (t - 0.4)) after 0.4 s; no braking; 3 s.
# OUT/run.csv, headerless, 17 significant digits, one row every 20 steps and at step 0 (after Initialize, before the
# first Synchronize): variant, step, time [s], chassis reference position xyz [m], rotation e0..e3, GetSpeed [m/s],
# spindle angular speeds FL FR RL RR [rad/s], gear, engine motor speed [rad/s] (ChEngine::GetMotorSpeed), vehicle
# mass [kg], transmission motorshaft speed [rad/s] (GetOutputMotorshaftSpeed), powertrain output torque [N m]
# (ChPowertrainAssembly::GetOutputTorque), engine motor torque [N m] (GetOutputMotorshaftTorque).
set -euo pipefail
build=$(realpath "${1:?Provide the shared Chrono build directory with Chrono_vehicle}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/models-cars2-run.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/main.cpp" <<'CPP'
#include <cmath>
#include <cstdio>
#include <string>
#include "chrono/solver/ChIterativeSolver.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/terrain/RigidTerrain.h"
#include "chrono_models/vehicle/hmmwv/HMMWV.h"

using namespace chrono;
using namespace chrono::vehicle;

template <class Model>
static void run(int variant, int steps) {
    Model model;
    model.SetTireType(TireModelType::TMEASY);
    model.SetEngineType(EngineModelType::SIMPLE_MAP);
    model.SetTransmissionType(TransmissionModelType::AUTOMATIC_SIMPLE_MAP);
    model.SetInitPosition(ChCoordsys<>(ChVector3d(0, 0, 0.5), QUNIT));
    model.Initialize();
    auto& vehicle = model.GetVehicle();
    auto sys = model.GetSystem();
    RigidTerrain terrain(sys);
    auto mat = chrono_types::make_shared<ChContactMaterialNSC>();
    mat->SetFriction(0.9f);
    terrain.AddPatch(mat, ChCoordsys<>(ChVector3d(0, 0, 0), QUNIT), 200, 200);
    terrain.Initialize();
    const double step = 1e-3;
    for (int i = 0; i <= steps; i++) {
        double t = sys->GetChTime();
        if (i % 20 == 0) {
            const auto& ref = vehicle.GetChassisBody()->GetFrameRefToAbs();
            std::printf("%d,%d,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g", variant, i, t,
                        ref.GetPos().x(), ref.GetPos().y(), ref.GetPos().z(), ref.GetRot().e0(), ref.GetRot().e1(),
                        ref.GetRot().e2(), ref.GetRot().e3(), vehicle.GetSpeed());
            for (int a = 0; a < 2; a++)
                for (auto side : {LEFT, RIGHT})
                    std::printf(",%.17g", vehicle.GetSpindleOmega(a, side));
            std::printf(",%d,%.17g,%.17g,%.17g,%.17g,%.17g\n", vehicle.GetTransmission()->GetCurrentGear(),
                        vehicle.GetEngine()->GetMotorSpeed(), vehicle.GetMass(),
                        vehicle.GetTransmission()->GetOutputMotorshaftSpeed(),
                        vehicle.GetPowertrainAssembly()->GetOutputTorque(),
                        vehicle.GetEngine()->GetOutputMotorshaftTorque());
        }
        if (i == steps)
            break;
        DriverInputs in;
        in.m_throttle = t < 0.2 ? 0 : std::min(1.0, (t - 0.2) / 0.3);
        in.m_steering = t > 0.4 ? 0.6 * std::sin(CH_2PI * (t - 0.4)) : 0;
        in.m_braking = 0;
        in.m_clutch = 0;
        terrain.Synchronize(t);
        model.Synchronize(t, in, terrain);
        terrain.Advance(step);
        model.Advance(step);
    }
}

int main(int argc, char** argv) {
    SetVehicleDataPath(std::string(argv[1]) + "/data/vehicle/");
    run<hmmwv::HMMWV_Full>(0, 3000);
    run<hmmwv::HMMWV_Reduced>(1, 3000);
}
CPP
models="$root/src/chrono_models/vehicle"
sources=()
for f in "$models"/hmmwv/*.cpp "$models"/hmmwv/*/*.cpp; do
    sources+=("$f")
done
"${CXX:-$compiler}" -std=c++17 -O1 -DNDEBUG -DCH_API_COMPILE_MODELS -I"$root/src" \
    -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" -isystem "$eigen" "$tmp/main.cpp" "${sources[@]}" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$tmp/run"
"$tmp/run" "$root" | grep -v -e '^Loaded' > "$out/run.csv"
