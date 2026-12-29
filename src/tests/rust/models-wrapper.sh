#!/usr/bin/env bash
# Usage: bash models-wrapper.sh BUILD OUT
# Builds vehicles through the compiled wrapper classes of chrono_models/vehicle (hmmwv::HMMWV_Full, hmmwv::HMMWV_Reduced) and steps them
# with the wrapper's Synchronize and Advance on a flat RigidTerrain patch (friction 0.9f) in steps of 1 ms.
# Variant 0: HMMWV_Full with its defaults (NSC, AWD, simple brakes, Pitman arm, EngineModelType::SHAFTS,
# TransmissionModelType::AUTOMATIC_SHAFTS) and TireModelType::TMEASY, SetInitPosition (0, 0, 0.5), Initialize.
# Variant 1: the same with 2000 iterations of the ChVehicle solver (Barzilai-Borwein, 150 by default), which
# separates modelling differences from solver noise. Variants 2 and 3: the same as 0 and 1 with hmmwv::HMMWV_Reduced
# (its defaults: rack-pinion steering, reduced double wishbones).
# Driver inputs (time t in s, ChSystem::GetChTime): throttle 0 until 0.2 s, then (t - 0.2) / 0.3 up to 1;
# steering 0.6 sin(2 pi (t - 0.4)) after 0.4 s; no braking; 1.5 s.
# OUT/run.csv, headerless, 17 significant digits, one row every 20 steps and at step 0 (after Initialize, before the
# first Synchronize): variant, step, time [s], chassis reference position xyz [m], rotation e0..e3, GetSpeed [m/s],
# spindle angular speeds FL FR RL RR [rad/s], gear, engine motor speed [rad/s], vehicle mass [kg] (GetMass after
# the wrapper recomputed the inertia properties), tire mass [kg] of the front left tire.
# OUT/column-legacy.csv reproduces the pre-#648 shaft axis.
# OUT/column.csv: HMMWV_Full with fixed chassis, no ground contact, 2000 iterations. Columns are the
# rigid flag, step, motor command (rad), shaft angles (rad) and speeds (rad/s) in C, C1, A1, A order.
set -euo pipefail
build=$(realpath "${1:?Provide the shared Chrono build directory with Chrono_vehicle}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/models-wrapper.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/main.cpp" <<'CPP'
#include <cmath>
#include <cstdio>
#include <string>
#include "pitman-column.h"
#include "chrono/solver/ChIterativeSolver.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/wheeled_vehicle/steering/ChPitmanArmShafts.h"
#include "chrono_vehicle/terrain/RigidTerrain.h"
#include "chrono_models/vehicle/hmmwv/HMMWV.h"

using namespace chrono;
using namespace chrono::vehicle;

template <class Model>
static void run(int variant) {
    Model model;
    model.SetTireType(TireModelType::TMEASY);
    model.SetInitPosition(ChCoordsys<>(ChVector3d(0, 0, 0.5), QUNIT));
    model.Initialize();
    auto& vehicle = model.GetVehicle();
    auto sys = model.GetSystem();
    if (variant % 2 == 1)
        sys->GetSolver()->AsIterative()->SetMaxIterations(2000);
    RigidTerrain terrain(sys);
    auto mat = chrono_types::make_shared<ChContactMaterialNSC>();
    mat->SetFriction(0.9f);
    terrain.AddPatch(mat, ChCoordsys<>(ChVector3d(0, 0, 0), QUNIT), 200, 200);
    terrain.Initialize();
    const double step = 1e-3;
    for (int i = 0; i <= 1500; i++) {
        double t = sys->GetChTime();
        if (i % 20 == 0) {
            const auto& ref = vehicle.GetChassisBody()->GetFrameRefToAbs();
            std::printf("%d,%d,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g", variant, i, t,
                        ref.GetPos().x(), ref.GetPos().y(), ref.GetPos().z(), ref.GetRot().e0(), ref.GetRot().e1(),
                        ref.GetRot().e2(), ref.GetRot().e3(), vehicle.GetSpeed());
            for (int a = 0; a < 2; a++)
                for (auto side : {LEFT, RIGHT})
                    std::printf(",%.17g", vehicle.GetSpindleOmega(a, side));
            std::printf(",%d,%.17g,%.17g,%.17g\n", vehicle.GetTransmission()->GetCurrentGear(),
                        vehicle.GetEngine()->GetMotorSpeed(), vehicle.GetMass(),
                        vehicle.GetAxle(0)->m_wheels[LEFT]->GetTire()->GetMass());
        }
        if (i == 1500)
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

static void columns(bool legacy) {
    for (bool rigid : {false, true}) {
        hmmwv::HMMWV_Full model;
        model.SetContactMethod(ChContactMethod::NSC);
        model.SetTireType(TireModelType::TMEASY);
        model.SetChassisFixed(true);
        model.SetSteeringType(SteeringTypeWV::PITMAN_ARM_SHAFTS);
        model.SetRigidSteeringColumn(rigid);
        model.SetInitPosition(ChCoordsys<>(ChVector3d(0, 0, 1), QUNIT));
        model.Initialize();
        auto sys = model.GetSystem();
        sys->GetSolver()->AsIterative()->SetMaxIterations(2000);
        CheckPitmanColumn(*sys, legacy);
        auto& s = *std::static_pointer_cast<ChPitmanArmShafts>(model.GetVehicle().GetSteering(0));
        RigidTerrain terrain(sys);
        terrain.Initialize();
        for (int i = 1; i <= 6; ++i) {
            const double t = sys->GetChTime();
            terrain.Synchronize(t);
            DriverInputs d{};
            d.m_steering = i * 0.0001;
            model.Synchronize(t, d, terrain);
            terrain.Advance(1e-3);
            model.Advance(1e-3);
            double command, derivative;
            std::vector<double> angles, speeds, violations;
            ChVector3d omega;
            s.GetShaftInformation(sys->GetChTime(), command, derivative, angles, speeds, violations, omega);
            std::printf("%d,%d,%.17g", (int)rigid, i, command);
            for (double v : angles)
                std::printf(",%.17g", v);
            for (double v : speeds)
                std::printf(",%.17g", v);
            std::puts("");
        }
    }
}

int main(int argc, char** argv) {
    SetVehicleDataPath(std::string(argv[1]) + "/data/vehicle/");
    if (argc > 2) {
        columns(std::string(argv[2]) == "legacy");
        return 0;
    }
    run<hmmwv::HMMWV_Full>(0);
    run<hmmwv::HMMWV_Full>(1);
    run<hmmwv::HMMWV_Reduced>(2);
    run<hmmwv::HMMWV_Reduced>(3);
}
CPP
models="$root/src/chrono_models/vehicle"
sources=()
for f in "$models"/hmmwv/*.cpp "$models"/hmmwv/*/*.cpp; do
    sources+=("$f")
done
"${CXX:-$compiler}" -std=c++17 -O1 -DNDEBUG -DCH_API_COMPILE_MODELS -I"$root/src" -I"$root/src/tests/rust" \
    -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" -isystem "$eigen" "$tmp/main.cpp" "${sources[@]}" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$tmp/run"
"$tmp/run" "$root" | grep -v -e '^Loaded' > "$out/run.csv"
"$tmp/run" "$root" columns | grep -v -e '^Loaded' > "$out/column.csv"
"$tmp/run" "$root" legacy | grep -v -e '^Loaded' > "$out/column-legacy.csv"
