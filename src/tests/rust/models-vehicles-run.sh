#!/usr/bin/env bash
# Usage: bash models-vehicles-run.sh BUILD OUT [SWEEPS] (shared Chrono_core and Chrono_vehicle)
# Optional SWEEPS sets the Barzilai-Borwein iteration limit. Omit for the default of 150.
# Steps the compiled Duro_Vehicle and U401_Vehicle classes (BrakeType::SHAFTS, NSC) on a flat RigidTerrain patch
# (friction 0.9f) with Synchronize and Advance for 200 steps of 1 ms from rest at (0, 0, 0.5), Initialize as their
# classes do, with the driven suspension indexes [1, 1] of Duro_Vehicle.cpp:255-256 and U401_Vehicle.cpp:125-126.
# Variant 0: Duro_Vehicle with Duro_EngineShafts, Duro_AutomaticTransmissionShafts and Duro_TMeasyTire; variant 1:
# U401_Vehicle with U401_EngineSimpleMap, U401_AutomaticTransmissionSimpleMap and U401_TMeasyTire.
# Driver inputs by step i: settle with no input for i < 50, throttle 1 from i = 50, steering 0.5 from i = 120.
# OUT/run.csv, headerless, 17 significant digits, one row per step from 0 (after Initialize, before the first
# Synchronize) to 200: variant, step, time [s], chassis reference position xyz [m], rotation e0..e3, GetSpeed [m/s],
# spindle angular speeds FL FR RL RR [rad/s], the speeds [rad/s] of the driveshaft, the front and the rear
# differential boxes of ChShaftsDriveline4WD, the torques [N.m] that the front and the rear differentials
# (ChShaftsPlanetary reactions on their left axle shaft) apply, the driveline spindle torques FL FR RL RR
# [N.m] (ChShaftsDriveline4WD::GetSpindleTorque), the engine motor speed [rad/s] and the vehicle mass [kg].
# Both differentials sit on the rear axle shafts, so the front spindle torques stay 0 and the front differential
# torque acts on the rear axle. The program reads private members, so it is built with -fno-access-control; the
# model sources are compiled here.
set -euo pipefail
build=$(realpath "${1:?Provide the shared Chrono build directory with Chrono_vehicle}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/models-vehicles-run.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/main.cpp" <<'CPP'
#include <cstdio>
#include <string>
#include "chrono/solver/ChIterativeSolver.h"
#include <memory>
#include "chrono_vehicle/ChPowertrainAssembly.h"
#include "chrono_vehicle/terrain/RigidTerrain.h"
#include "chrono_vehicle/wheeled_vehicle/driveline/ChShaftsDriveline4WD.h"
#include "chrono_models/vehicle/duro/Duro_Vehicle.h"
#include "chrono_models/vehicle/duro/Duro_EngineShafts.h"
#include "chrono_models/vehicle/duro/Duro_AutomaticTransmissionShafts.h"
#include "chrono_models/vehicle/duro/Duro_TMeasyTire.h"
#include "chrono_models/vehicle/unimog/U401_Vehicle.h"
#include "chrono_models/vehicle/unimog/U401_EngineSimpleMap.h"
#include "chrono_models/vehicle/unimog/U401_AutomaticTransmissionSimpleMap.h"
#include "chrono_models/vehicle/unimog/U401_TMeasyTire.h"

using namespace chrono;
using namespace chrono::vehicle;

template <typename V, typename E, typename T, typename Tire>
static void run(int variant, int sweeps) {
    V vehicle(false, BrakeType::SHAFTS, SteeringTypeWV::PITMAN_ARM, ChContactMethod::NSC);
    vehicle.Initialize(ChCoordsys<>(ChVector3d(0, 0, 0.5), QUNIT), 0);
    auto engine = chrono_types::make_shared<E>("Engine");
    auto transmission = chrono_types::make_shared<T>("Transmission");
    auto powertrain = chrono_types::make_shared<ChPowertrainAssembly>(engine, transmission);
    vehicle.InitializePowertrain(powertrain);
    for (auto& axle : vehicle.GetAxles())
        for (auto& wheel : axle->GetWheels())
            vehicle.InitializeTire(chrono_types::make_shared<Tire>("Tire"), wheel, VisualizationType::NONE);
    auto sys = vehicle.GetSystem();
    if (sweeps > 0)
        sys->GetSolver()->AsIterative()->SetMaxIterations(sweeps);
    RigidTerrain terrain(sys);
    auto mat = chrono_types::make_shared<ChContactMaterialNSC>();
    mat->SetFriction(0.9f);
    terrain.AddPatch(mat, ChCoordsys<>(ChVector3d(0, 0, 0), QUNIT), 200, 200);
    terrain.Initialize();
    auto line = std::dynamic_pointer_cast<ChShaftsDriveline4WD>(vehicle.GetDriveline());
    const double step = 1e-3;
    for (int i = 0; i <= 200; i++) {
        const double t = sys->GetChTime();
        const auto& ref = vehicle.GetChassisBody()->GetFrameRefToAbs();
        std::printf("%d,%d,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g", variant, i, t, ref.GetPos().x(),
                    ref.GetPos().y(), ref.GetPos().z(), ref.GetRot().e0(), ref.GetRot().e1(), ref.GetRot().e2(),
                    ref.GetRot().e3(), vehicle.GetSpeed());
        for (int a = 0; a < 2; a++)
            for (auto side : {LEFT, RIGHT})
                std::printf(",%.17g", vehicle.GetSpindleOmega(a, side));
        std::printf(",%.17g,%.17g,%.17g,%.17g,%.17g", line->m_driveshaft->GetPosDt(),
                    line->m_front_differentialbox->GetPosDt(), line->m_rear_differentialbox->GetPosDt(),
                    line->m_front_differential->GetReaction2(), line->m_rear_differential->GetReaction2());
        for (int a = 0; a < 2; a++)
            for (auto side : {LEFT, RIGHT})
                std::printf(",%.17g", line->GetSpindleTorque(a, side));
        std::printf(",%.17g,%.17g\n", engine->GetMotorSpeed(), vehicle.GetMass());
        if (i == 200)
            break;
        DriverInputs in;
        in.m_throttle = i < 50 ? 0 : 1;
        in.m_steering = i < 120 ? 0 : 0.5;
        in.m_braking = 0;
        in.m_clutch = 0;
        terrain.Synchronize(t);
        vehicle.Synchronize(t, in, terrain);
        terrain.Advance(step);
        vehicle.Advance(step);
    }
}

int main(int argc, char** argv) {
    const int sweeps = argc > 1 ? std::stoi(argv[1]) : 0;
    run<duro::Duro_Vehicle, duro::Duro_EngineShafts, duro::Duro_AutomaticTransmissionShafts, duro::Duro_TMeasyTire>(0, sweeps);
    run<unimog::U401_Vehicle, unimog::U401_EngineSimpleMap, unimog::U401_AutomaticTransmissionSimpleMap,
        unimog::U401_TMeasyTire>(1, sweeps);
}
CPP
models="$root/src/chrono_models/vehicle"
sources=()
for f in "$models"/duro/*.cpp "$models"/unimog/*.cpp; do
    case "$f" in */Duro.cpp | */U401.cpp) ;; *) sources+=("$f") ;; esac
done
arch=
if [[ -r "$build/build.ninja" ]]; then
    arch=$(grep -m1 -o -E -- '-march=[A-Za-z0-9_-]+' "$build/build.ninja" || true)
fi
read -r -a flags <<< "${GEN_ARCH_FLAGS-$arch}"
"${CXX:-$compiler}" -std=c++17 -ffp-contract=off "${flags[@]}" -O1 -DNDEBUG -fno-access-control -DCH_API_COMPILE_MODELS -I"$root/src" \
    -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" -isystem "$eigen" "$tmp/main.cpp" "${sources[@]}" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$tmp/run"
"$tmp/run" "${@:3}" | grep -v -e '^Loaded' -e '^Buggy' > "$out/run.csv"
