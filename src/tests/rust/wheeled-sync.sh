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
# 2000 iterations, which separates modelling differences from solver noise; variant 2 the same solver with 4096
# iterations, converged to three digits (16384 iterations give the same restarted errors).
# OUT/sync.csv, headerless, 17 significant digits, one row every 20 steps and at step 0 (after Initialize, before the
# first Synchronize):
#   variant, step, time, chassis reference position xyz, rotation e0..e3, GetSpeed, spindle omegas FL FR RL RR,
#   gear, engine motorshaft speed, transmission motorshaft speed, driveline driveshaft speed,
#   powertrain output torque, vehicle mass, last step whose Advance changed the gear (-1 before any shift).
# OUT/state.csv, headerless, 17 significant digits, variant 0 only: the state that a restart needs, on the same steps.
# OUT/converged.csv: the same state rows for variant 2 (first column 2).
#   First a row "0,-1,nb,ns,nt" with the mass of each moving body (sys->GetBodies() order, fixed bodies left out) and
#   the inertia of each shaft (sys->GetShafts() order). Then per step: 0, step, time, time of the last Synchronize
#   (last_x of the steering ChFunctionSetpoint, 0 before the first), steering setpoint Y and Y_dx, gear, time of the
#   last gear shift (0 before any), powertrain output torque, throttle of the thermal engine (the input of the last
#   Synchronize, which the next Synchronize reads through GetOutputMotorshaftTorque), GetOutputMotorshaftTorque; per moving body COM position xyz, rotation e0..e3,
#   COM velocity xyz, angular velocity in world axes xyz; per shaft angle and speed; per tire (axle order, left then
#   right) the Dahl bristle states brx, bry and the force and moment of the last Advance in the contact frame
#   (m_tireforce, zero out of contact); per brake (axle order, left then right) GetBrakeTorque, the torque of the
#   last Synchronize, which ChLinkLockBrake applies in the next step.
# OUT/names.txt lists the body and shaft names in the order of state.csv.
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
#include <vector>
#include "chrono/solver/ChIterativeSolver.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/ChPowertrainAssembly.h"
#include "chrono_vehicle/powertrain/ChEngineShafts.h"
#include "chrono_vehicle/powertrain/ChAutomaticTransmissionShafts.h"
#include "chrono_vehicle/terrain/RigidTerrain.h"
#include "chrono_vehicle/utils/ChVehicleUtilsJSON.h"
#include "chrono_vehicle/wheeled_vehicle/vehicle/WheeledVehicle.h"
#include "chrono_vehicle/wheeled_vehicle/tire/ChTMeasyTire.h"
#include "chrono/physics/ChLinkMotorRotationAngle.h"
#include "chrono/functions/ChFunctionSetpoint.h"

using namespace chrono;
using namespace chrono::vehicle;

// Reads the protected Dahl states through a member pointer, which a derived class may name.
struct PeekTire : ChTMeasyTire {
    using ChTMeasyTire::GetInternalStates;
};

static FILE* state_file = nullptr;
static FILE* state_files[3] = {nullptr, nullptr, nullptr};
static FILE* names_file = nullptr;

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
    if (variant == 2) {
        sys->GetSolver()->AsIterative()->SetMaxIterations(4096);
    }
    state_file = state_files[variant];
    RigidTerrain terrain(sys);
    auto mat = chrono_types::make_shared<ChContactMaterialNSC>();
    mat->SetFriction(0.9f);
    terrain.AddPatch(mat, ChCoordsys<>(ChVector3d(0, 0, 0), QUNIT), 200, 200);
    terrain.Initialize();

    auto shafts = std::dynamic_pointer_cast<ChAutomaticTransmissionShafts>(transmission);
    auto engine_shafts = std::dynamic_pointer_cast<ChEngineShafts>(engine);
    const double step = 1e-3;
    int shift = -1;
    double shift_time = 0, last_sync = 0, throttle = 0;
    std::shared_ptr<ChFunctionSetpoint> setpoint;
    for (auto& link : sys->GetLinks())
        if (auto motor = std::dynamic_pointer_cast<ChLinkMotorRotationAngle>(link))
            setpoint = std::dynamic_pointer_cast<ChFunctionSetpoint>(motor->GetAngleFunction());
    std::vector<std::shared_ptr<ChBody>> bodies;
    for (auto& b : sys->GetBodies())
        if (!b->IsFixed())
            bodies.push_back(b);
    std::vector<std::shared_ptr<ChTMeasyTire>> tires;
    for (auto& axle : vehicle.GetAxles())
        for (auto& wheel : axle->GetWheels())
            tires.push_back(std::dynamic_pointer_cast<ChTMeasyTire>(wheel->GetTire()));
    const auto& shafts_all = sys->GetShafts();
    if (state_file) {
        std::fprintf(state_file, "%d,-1,%d,%d,%d", variant, (int)bodies.size(), (int)shafts_all.size(), (int)tires.size());
        for (auto& b : bodies) {
            std::fprintf(state_file, ",%.17g", b->GetMass());
            if (variant == 0)
                std::fprintf(names_file, "body %s\n", b->GetName().c_str());
        }
        for (auto& s : shafts_all) {
            std::fprintf(state_file, ",%.17g", s->GetInertia());
            if (variant == 0)
                std::fprintf(names_file, "shaft %s\n", s->GetName().c_str());
        }
        std::fprintf(state_file, "\n");
    }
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
            if (state_file) {
                std::fprintf(state_file, "%d,%d,%.17g,%.17g,%.17g,%.17g,%d,%.17g,%.17g,%.17g,%.17g", variant, i, t, last_sync,
                             setpoint->GetVal(t), setpoint->GetDer(t), transmission->GetCurrentGear(), shift_time,
                             powertrain->GetOutputTorque(), throttle, engine->GetOutputMotorshaftTorque());
                for (auto& b : bodies) {
                    const auto& p = b->GetPos();
                    const auto& q = b->GetRot();
                    const auto& v = b->GetPosDt();
                    const auto w = b->GetAngVelParent();
                    std::fprintf(state_file, ",%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g",
                                 p.x(), p.y(), p.z(), q.e0(), q.e1(), q.e2(), q.e3(), v.x(), v.y(), v.z(), w.x(), w.y(),
                                 w.z());
                }
                for (auto& s : shafts_all)
                    std::fprintf(state_file, ",%.17g,%.17g", s->GetPos(), s->GetPosDt());
                for (auto& tire : tires) {
                    ChVector2d dahl;
                    ((*tire).*(&PeekTire::GetInternalStates))(dahl);
                    ChCoordsys<> frame;
                    auto f = tire->ReportTireForceLocal(&terrain, frame);
                    std::fprintf(state_file, ",%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g", dahl[0], dahl[1],
                                 f.force.x(), f.force.y(), f.force.z(), f.moment.x(), f.moment.y(), f.moment.z());
                }
                for (auto& axle : vehicle.GetAxles())
                    for (auto& brake : {axle->m_brake_left, axle->m_brake_right})
                        std::fprintf(state_file, ",%.17g", brake->GetBrakeTorque());
                std::fprintf(state_file, "\n");
            }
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
        if (transmission->GetCurrentGear() != gear) {
            shift = i;
            shift_time = t;
        }
        last_sync = t;
        throttle = in.m_throttle;
    }
}

int main(int argc, char** argv) {
    SetVehicleDataPath(std::string(argv[1]) + "/data/vehicle/");
    state_files[0] = std::fopen(argv[2], "w");
    state_files[2] = std::fopen(argv[4], "w");
    names_file = std::fopen(argv[3], "w");
    run(0);
    run(1);
    run(2);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O1 -DNDEBUG -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" \
    -isystem "$eigen" "$tmp/main.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$tmp/sync"
"$tmp/sync" "$repo" "$out/state.csv" "$out/names.txt" "$out/converged.csv" | grep -v '^Loaded' > "$out/sync.csv"
