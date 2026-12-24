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
#   powertrain output torque, vehicle mass, last step whose Advance changed the gear (-1 before any shift),
# then the state that a restart needs, at the same instant:
#   the count of the movable bodies, then for each in ChSystem order: mass, centre of mass xyz, rotation of the
#   centre-of-mass frame e0..e3, velocity of the centre of mass xyz, angular velocity in world axes xyz;
#   the count of the shafts, then for each in ChSystem order: inertia, angle, speed;
#   for each tire (front left, front right, rear left, rear right): the bristle deflections brx and bry of
#   ChTMeasyTire, the force and moment of its last Advance in the contact frame (ReportTireForceLocal), 1 when the
#   last Synchronize found contact;
#   for each brake in the same order: modulation, locked, brake torque, last_dir and must_stick of ChLinkLockBrake;
#   the time of the last gear shift of the transmission;
#   the ChFunctionSetpoint of the Pitman arm: Y, Y_dx, last_x and last_Y (ChPitmanArm::Synchronize commands
#   SetSetpoint(max angle * steering, time) with the summed system time);
#   the throttle held by the thermal engine (the input of the last Synchronize) and the engine output torque
#   (GetOutputMotorshaftTorque, the reaction of the last Update, which the next Synchronize hands the transmission);
#   the driver inputs of the next 20 Synchronize calls, at the summed system times: throttle, steering, braking.
# The members that have no getter are read through access macros in the generator only.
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
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <functional>
#include <iostream>
#include <list>
#include <map>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <unordered_map>
#include <vector>
// Members without a getter (bristles, setpoint history, shift time, brake state) are read directly.
#define private public
#define protected public
#include "chrono/solver/ChIterativeSolver.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/ChPowertrainAssembly.h"
#include "chrono_vehicle/powertrain/ChEngineShafts.h"
#include "chrono_vehicle/powertrain/ChAutomaticTransmissionShafts.h"
#include "chrono_vehicle/terrain/RigidTerrain.h"
#include "chrono_vehicle/utils/ChVehicleUtilsJSON.h"
#include "chrono_vehicle/wheeled_vehicle/vehicle/WheeledVehicle.h"
#include "chrono_vehicle/wheeled_vehicle/steering/ChPitmanArm.h"
#include "chrono_vehicle/wheeled_vehicle/brake/ChBrakeSimple.h"
#include "chrono_vehicle/wheeled_vehicle/tire/ChTMeasyTire.h"
#include "chrono/functions/ChFunctionSetpoint.h"

using namespace chrono;
using namespace chrono::vehicle;

static void p(double v) {
    std::printf(",%.17g", v);
}

static void inputs(double t, DriverInputs& in) {
    in.m_throttle = t < 0.2 ? 0 : (t < 2.2 ? std::min(1.0, (t - 0.2) / 0.3) : 0);
    in.m_steering = (t > 0.4 && t < 1.65) ? 0.6 * std::sin(CH_2PI * (t - 0.4)) : 0;
    in.m_braking = t < 2.3 ? 0 : 0.8;
    in.m_clutch = 0;
}

static void state(WheeledVehicle& vehicle, ChEngineShafts& engine, ChAutomaticTransmissionShafts& transmission, double t) {
    auto sys = vehicle.GetSystem();
    int bodies = 0;
    for (auto& b : sys->GetBodies())
        bodies += !b->IsFixed();
    std::printf(",%d", bodies);
    for (auto& b : sys->GetBodies()) {
        if (b->IsFixed())
            continue;
        const auto& com = b->GetFrameCOMToAbs();
        p(b->GetMass());
        for (double v : {com.GetPos().x(), com.GetPos().y(), com.GetPos().z(), com.GetRot().e0(), com.GetRot().e1(),
                         com.GetRot().e2(), com.GetRot().e3(), com.GetPosDt().x(), com.GetPosDt().y(),
                         com.GetPosDt().z()})
            p(v);
        const auto w = b->GetAngVelParent();
        p(w.x()), p(w.y()), p(w.z());
    }
    std::printf(",%d", (int)sys->GetShafts().size());
    for (auto& s : sys->GetShafts())
        p(s->GetInertia()), p(s->GetPos()), p(s->GetPosDt());
    for (auto& axle : vehicle.GetAxles())
        for (auto& wheel : axle->GetWheels()) {
            auto tire = std::dynamic_pointer_cast<ChTMeasyTire>(wheel->GetTire());
            ChVector2d bristles;
            tire->GetInternalStates(bristles);
            p(bristles[0]), p(bristles[1]);
            const auto& f = tire->m_tireforce;
            p(f.force.x()), p(f.force.y()), p(f.force.z()), p(f.moment.x()), p(f.moment.y()), p(f.moment.z());
            std::printf(",%d", (int)tire->m_data.in_contact);
        }
    for (auto& axle : vehicle.GetAxles())
        for (auto brake : {axle->m_brake_left, axle->m_brake_right}) {
            auto simple = std::dynamic_pointer_cast<ChBrakeSimple>(brake);
            p(simple->m_modulation);
            std::printf(",%d", (int)simple->m_locked);
            p(simple->m_brake->brake_torque);
            std::printf(",%d,%d", simple->m_brake->last_dir, (int)simple->m_brake->must_stick);
        }
    p(transmission.m_last_time_gearshift);
    auto pitman = std::dynamic_pointer_cast<ChPitmanArm>(vehicle.GetSteering(0));
    auto fun = std::static_pointer_cast<ChFunctionSetpoint>(pitman->m_revolute->GetAngleFunction());
    p(fun->Y), p(fun->Y_dx), p(fun->last_x), p(fun->last_Y);
    p(engine.m_engine->throttle), p(engine.GetOutputMotorshaftTorque());
    double time = t;
    for (int k = 0; k < 20; k++) {
        DriverInputs in;
        inputs(time, in);
        p(in.m_throttle), p(in.m_steering), p(in.m_braking);
        time += 1e-3;
    }
}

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
            std::printf(",%d,%.17g,%.17g,%.17g,%.17g,%.17g,%d", transmission->GetCurrentGear(),
                        engine->GetMotorSpeed(), transmission->GetOutputMotorshaftSpeed(),
                        vehicle.GetDriveline()->GetOutputDriveshaftSpeed(), powertrain->GetOutputTorque(),
                        vehicle.GetMass(), shift);
            state(vehicle, *engine_shafts, *shafts, t);
            std::printf("\n");
        }
        if (i == 2600)
            break;
        DriverInputs in;
        inputs(t, in);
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
