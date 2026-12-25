#!/usr/bin/env bash
# Usage: bash models-man-wrapper.sh BUILD OUT
# The compiled wrapper classes man::MAN_5t, MAN_7t and MAN_10t on a flat RigidTerrain patch (friction 0.9f), stepped by
# their own Synchronize and Advance in steps of 1 ms with the ChVehicle solver (Barzilai-Borwein) at 4096 iterations.
# Variants, each with TMeasy tires at SetInitPosition((1, 2, 0.65), 0.3 rad about Z):
#   0 MAN_5t, 1 MAN_7t, 2 MAN_7t with SetDriveline6WD, 3 MAN_10t, 4 MAN_10t with SetDriveline8WD: the constructor
#     defaults (EngineModelType::SIMPLE_MAP, TransmissionModelType::AUTOMATIC_SIMPLE_MAP, BrakeType::SIMPLE);
#   5 MAN_5t and 6 MAN_10t with SetDriveline8WD, both with BrakeType::SHAFTS;
#   7 MAN_5t with EngineModelType::SIMPLE, SetInitFwdVel(4), SetInitWheelAngVel(6, 6.5, 7, 7.5), EnableBrakeLocking
#     and SetAerodynamicDrag(0.5, 50, 1.2);
#   8 MAN_5t with SetContactMethod(SMC), SetTireStepSize(2e-4) and SetTireCollisionType(ENVELOPE).
# Driver inputs (time t in s): throttle 0 until 0.1 s, then (t - 0.1) / 0.2 up to 1, 0 after 1.15 s; steering
# 0.6 sin(2 pi (t - 0.3)) from 0.3 s to 0.8 s; braking 0.6 from 1.2 s, 1 from 1.3 s.
# OUT/man-wrapper.csv, headerless, 17 significant digits. A replay restarts from the state row of each window and takes
# 20 steps to the result row. Rows start with variant and kind:
#   0 (after Initialize): GetVehicle().GetMass() then, the sum of the masses of the vehicle bodies with the tire bodies
#     included, tire mass, number of axles, of moving bodies, of shafts and of steering motors; the mass of each body
#     (sys->GetBodies() order), the inertia of each shaft (sys->GetShafts() order);
#   1 (state at the start of a window): step, time, time of the last Synchronize (0 before the first), throttle and
#     braking of the last Synchronize; gear, engine GetMotorSpeed and GetOutputMotorshaftTorque, transmission
#     GetOutputMotorshaftSpeed and GetOutputDriveshaftTorque, driveline GetOutputDriveshaftSpeed; per steering motor the
#     value and derivative of its ChFunctionSetpoint; per body COM position xyz, rotation e0..e3, COM velocity xyz,
#     world angular velocity xyz; per shaft angle and speed; per tire (axle order, left then right) the bristle states
#     and the force and moment of the last Advance in the contact frame; per brake GetBrakeTorque;
#   2 (result after a window): step, chassis reference position xyz, rotation e0..e3, GetSpeed, GetSpindleOmega of
#     every wheel, gear, engine GetMotorSpeed and GetOutputMotorshaftTorque, transmission GetOutputMotorshaftSpeed and
#     GetOutputDriveshaftTorque, driveline GetOutputDriveshaftSpeed.
# OUT/man-wrapper-names.txt lists the body and shaft names.
set -euo pipefail
build=$(realpath "${1:?Provide the shared Chrono build directory with Chrono_vehicle}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/models-man-wrapper.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/main.cpp" <<'CPP'
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <functional>
#include <vector>
#include "chrono/functions/ChFunctionSetpoint.h"
#include "chrono/physics/ChLinkMotorRotationAngle.h"
#include "chrono/solver/ChIterativeSolver.h"
#include "chrono_models/vehicle/man/MAN_10t.h"
#include "chrono_models/vehicle/man/MAN_5t.h"
#include "chrono_models/vehicle/man/MAN_7t.h"
#include "chrono_vehicle/terrain/RigidTerrain.h"
#include "chrono_vehicle/wheeled_vehicle/tire/ChTMeasyTire.h"

using namespace chrono;
using namespace chrono::vehicle;
using namespace chrono::vehicle::man;

// Reads the protected Dahl states through a member pointer, which a derived class may name.
struct PeekTire : ChTMeasyTire {
    using ChTMeasyTire::GetInternalStates;
};

static FILE* csv;
static FILE* names;

static void put(double v) {
    std::fprintf(csv, ",%.17g", v);
}
static void put(const ChVector3d& v) {
    put(v.x());
    put(v.y());
    put(v.z());
}
static void put(const ChQuaternion<>& q) {
    put(q.e0());
    put(q.e1());
    put(q.e2());
    put(q.e3());
}

static DriverInputs driver(double t) {
    DriverInputs in;
    in.m_throttle = t < 0.1 || t > 1.15 ? 0 : std::min(1.0, (t - 0.1) / 0.2);
    in.m_steering = t > 0.3 && t < 0.8 ? 0.6 * std::sin(CH_2PI * (t - 0.3)) : 0;
    in.m_braking = t < 1.2 ? 0 : t < 1.3 ? 0.6 : 1;
    in.m_clutch = 0;
    return in;
}

template <class Model>
static void run(int variant, const std::vector<int>& windows, std::function<void(Model&)> options) {
    Model model;
    model.SetInitPosition(ChCoordsys<>(ChVector3d(1, 2, 0.65), QuatFromAngleZ(0.3)));
    options(model);
    model.Initialize();
    auto& vehicle = model.GetVehicle();
    auto sys = model.GetSystem();
    sys->GetSolver()->AsIterative()->SetMaxIterations(4096);
    const double mass = vehicle.GetMass();
    std::vector<std::shared_ptr<ChBody>> bodies;
    double total = 0;
    for (auto& b : sys->GetBodies())
        if (!b->IsFixed()) {
            bodies.push_back(b);
            total += b->GetMass();
        }
    RigidTerrain terrain(sys);
    auto mat = chrono_types::make_shared<ChContactMaterialNSC>();
    mat->SetFriction(0.9f);
    terrain.AddPatch(mat, ChCoordsys<>(ChVector3d(0, 0, 0), QUNIT), 200, 200);
    terrain.Initialize();
    std::vector<std::shared_ptr<ChFunctionSetpoint>> motors;
    for (auto& link : sys->GetLinks())
        if (auto motor = std::dynamic_pointer_cast<ChLinkMotorRotationAngle>(link))
            motors.push_back(std::dynamic_pointer_cast<ChFunctionSetpoint>(motor->GetAngleFunction()));
    std::vector<std::shared_ptr<ChTMeasyTire>> tires;
    for (auto& axle : vehicle.GetAxles())
        for (auto& wheel : axle->GetWheels())
            tires.push_back(std::dynamic_pointer_cast<ChTMeasyTire>(wheel->GetTire()));
    const auto& shafts = sys->GetShafts();
    std::fprintf(csv, "%d,0", variant);
    put(mass);
    put(total);
    put(tires[0]->GetMass());
    std::fprintf(csv, ",%d,%d,%d,%d", (int)vehicle.GetNumberAxles(), (int)bodies.size(), (int)shafts.size(), (int)motors.size());
    for (auto& b : bodies) {
        put(b->GetMass());
        std::fprintf(names, "%d body %s\n", variant, b->GetName().c_str());
    }
    for (auto& s : shafts) {
        put(s->GetInertia());
        std::fprintf(names, "%d shaft %s\n", variant, s->GetName().c_str());
    }
    std::fprintf(csv, "\n");
    auto engine = vehicle.GetEngine();
    auto transmission = vehicle.GetTransmission();
    auto power = [&] {
        std::fprintf(csv, ",%d", transmission->GetCurrentGear());
        put(engine->GetMotorSpeed());
        put(engine->GetOutputMotorshaftTorque());
        put(transmission->GetOutputMotorshaftSpeed());
        put(transmission->GetOutputDriveshaftTorque());
        put(vehicle.GetDriveline()->GetOutputDriveshaftSpeed());
    };
    const double step = 1e-3;
    double last = 0;
    DriverInputs in;
    in.m_throttle = in.m_steering = in.m_braking = in.m_clutch = 0;
    for (int i = 0; i <= windows.back() + 20; i++) {
        double t = sys->GetChTime();
        if (std::count(windows.begin(), windows.end(), i - 20)) {
            std::fprintf(csv, "%d,2,%d", variant, i);
            const auto& ref = vehicle.GetChassisBody()->GetFrameRefToAbs();
            put(ref.GetPos());
            put(ref.GetRot());
            put(vehicle.GetSpeed());
            for (int a = 0; a < (int)vehicle.GetNumberAxles(); a++)
                for (auto side : {LEFT, RIGHT})
                    put(vehicle.GetSpindleOmega(a, side));
            power();
            std::fprintf(csv, "\n");
        }
        if (std::count(windows.begin(), windows.end(), i)) {
            std::fprintf(csv, "%d,1,%d", variant, i);
            put(t);
            put(last);
            put(in.m_throttle);
            put(in.m_braking);
            power();
            for (auto& m : motors) {
                put(m->GetVal(t));
                put(m->GetDer(t));
            }
            for (auto& b : bodies) {
                put(b->GetPos());
                put(b->GetRot());
                put(b->GetPosDt());
                put(b->GetAngVelParent());
            }
            for (auto& s : shafts) {
                put(s->GetPos());
                put(s->GetPosDt());
            }
            for (auto& tire : tires) {
                ChVector2d dahl;
                ((*tire).*(&PeekTire::GetInternalStates))(dahl);
                ChCoordsys<> frame;
                auto f = tire->ReportTireForceLocal(&terrain, frame);
                put(dahl[0]);
                put(dahl[1]);
                put(f.force);
                put(f.moment);
            }
            for (auto& axle : vehicle.GetAxles())
                for (auto& brake : {axle->m_brake_left, axle->m_brake_right})
                    put(brake->GetBrakeTorque());
            std::fprintf(csv, "\n");
        }
        in = driver(t);
        terrain.Synchronize(t);
        model.Synchronize(t, in, terrain);
        terrain.Advance(step);
        model.Advance(step);
        last = t;
    }
}

int main(int argc, char** argv) {
    csv = std::fopen(argv[1], "w");
    names = std::fopen(argv[2], "w");
    // Settling, throttle onset, steering onset, turning, the end of the steering, throttle cut, braking onset (1.2 s),
    // full braking (1.3 s) and braking.
    const std::vector<int> all = {0, 95, 295, 550, 790, 1140, 1190, 1290, 1350};
    run<MAN_5t>(0, all, [](MAN_5t&) {});
    run<MAN_7t>(1, all, [](MAN_7t&) {});
    run<MAN_7t>(2, all, [](MAN_7t& m) { m.SetDriveline6WD(true); });
    run<MAN_10t>(3, all, [](MAN_10t&) {});
    run<MAN_10t>(4, all, [](MAN_10t& m) { m.SetDriveline8WD(true); });
    run<MAN_5t>(5, all, [](MAN_5t& m) { m.SetBrakeType(BrakeType::SHAFTS); });
    run<MAN_10t>(6, all, [](MAN_10t& m) {
        m.SetDriveline8WD(true);
        m.SetBrakeType(BrakeType::SHAFTS);
    });
    // A window that starts with locked hubs needs the lock itself: the last one starts before the lock.
    run<MAN_5t>(7, {0, 95, 295, 550, 1140, 1190, 1290}, [](MAN_5t& m) {
        m.SetEngineType(EngineModelType::SIMPLE);
        m.SetInitFwdVel(4);
        m.SetInitWheelAngVel({6, 6.5, 7, 7.5});
        m.EnableBrakeLocking(true);
        m.SetAerodynamicDrag(0.5, 50, 1.2);
    });
    run<MAN_5t>(8, {0, 95, 295, 550, 1140, 1290}, [](MAN_5t& m) {
        m.SetContactMethod(ChContactMethod::SMC);
        m.SetTireStepSize(2e-4);
        m.SetTireCollisionType(ChTire::CollisionType::ENVELOPE);
    });
    std::fclose(csv);
    std::fclose(names);
}
CPP
mapfile -t sources < <(find "$root/src/chrono_models/vehicle/man" -name '*.cpp' | sort)
"${CXX:-$compiler}" -std=c++17 -O1 -DNDEBUG -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" \
    -isystem "$eigen" "$tmp/main.cpp" "${sources[@]}" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core \
    -o "$tmp/wrapper"
CHRONO_DATA_DIR="$root/data/" "$tmp/wrapper" "$out/man-wrapper.csv" "$out/man-wrapper-names.txt"
