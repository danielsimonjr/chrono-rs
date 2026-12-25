#!/usr/bin/env bash
# Usage: bash models-cars3-wrappers.sh BUILD OUT
# The wrapper classes of the car models with TMeasy tires on a flat RigidTerrain patch (friction 0.9f), stepped by their
# Synchronize and Advance in steps of 1 ms with the Barzilai-Borwein solver of ChVehicle at 20000 iterations. Variants:
# 0 sedan::Sedan, 1 bmw::BMW_E90, 2 artcar::ARTcar, 3 gclass::G500 with shaft brakes and EngineModelType::SHAFTS (the
# class builds no powertrain for it), 4 gator::Gator, 5 citybus::CityBus (twin rear wheels), 6 jeep::Cherokee; the brake
# type is SIMPLE for 0, 4 and 5 and SHAFTS for the others (ARTcar has no choice).
# The vehicle starts at the height that puts its lowest tire on the ground, at 8 m/s with rolling wheels.
# Driver inputs (time t in s, the sum of the steps): throttle 0.5 until 0.1595 s, then 0; steering 0.4 sin(2 pi 10 (t - 0.08))
# between 0.0795 s and 0.1795 s; braking 0.5 from 0.1595 s. The arms of the Gator front suspension and
# the universal joints of the Sedan rear suspension get unit axes at a right angle (suspension-unit-axes.h).
# OUT/wrappers.csv, headerless, 17 digits, per variant:
#   variant, -1, counts of moving bodies, shafts and tires, start height (m), wheel speeds of the front and rear axle
#     (rad/s), m_tire_mass (kg), sum of the body masses (kg); then the body masses (GetBodies order) and the
#     shaft inertias (GetShafts order);
#   variant, step (every 20 up to 240, before Synchronize), time, last Synchronize time, steering value and rate
#     (ChFunctionSetpoint; the ChFunctionConst of a rack has rate 0), gear, engine GetMotorSpeed and
#     GetOutputMotorshaftTorque, transmission GetOutputMotorshaftSpeed and GetOutputDriveshaftTorque (0 without a
#     powertrain), driveline GetOutputDriveshaftSpeed; per body COM position, rotation e0..e3, COM velocity, angular
#     velocity in world axes; per shaft angle and speed; per tire (GetAxles, GetWheels order) the Dahl states brx, bry
#     and the force and moment of the last Advance in the contact frame; per axle and side the braking input of the last
#     Synchronize (GetBrakeTorque over the maximum torque of the class, 0 without a brake).
# OUT/names.txt lists the body and shaft names.
# Without ChronoModels_vehicle in the build, the model sources are compiled here.
set -euo pipefail
here=$(dirname "$(realpath "$0")")
build=$(realpath "${1:?Provide the Chrono build directory with Chrono_vehicle}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/models-cars3-wrappers.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/main.cpp" <<'CPP'
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <functional>
#include <limits>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <vector>

#include "suspension-unit-axes.h"

#include "chrono/functions/ChFunctionConst.h"
#include "chrono/functions/ChFunctionSetpoint.h"
#include "chrono/physics/ChLinkLockLinActuator.h"
#include "chrono/physics/ChLinkMotorRotationAngle.h"
#include "chrono/solver/ChIterativeSolver.h"
#include "chrono_vehicle/ChPowertrainAssembly.h"
#include "chrono_vehicle/terrain/RigidTerrain.h"
#include "chrono_vehicle/wheeled_vehicle/brake/ChBrakeShafts.h"
#include "chrono_vehicle/wheeled_vehicle/brake/ChBrakeSimple.h"
#include "chrono_vehicle/wheeled_vehicle/tire/ChTMeasyTire.h"
#include "chrono_models/vehicle/artcar/ARTcar.h"
#include "chrono_models/vehicle/bmw/BMW_E90.h"
#include "chrono_models/vehicle/citybus/CityBus.h"
#include "chrono_models/vehicle/gator/Gator.h"
#include "chrono_models/vehicle/gclass/G500.h"
#include "chrono_models/vehicle/jeep/Cherokee.h"
#include "chrono_models/vehicle/sedan/Sedan.h"

static FILE *rows, *names;

static double max_torque(ChBrake& b) {
    if (auto* s = dynamic_cast<ChBrakeSimple*>(&b))
        return s->GetMaxBrakingTorque();
    if (auto* s = dynamic_cast<ChBrakeShafts*>(&b))
        return s->GetMaxBrakingTorque();
    throw std::runtime_error("brake class");
}

// The start pose (height) and wheel speeds; the vehicle settles on its tires within the run.
template <class M, class F>
static std::unique_ptr<M> build(F options, double z, std::vector<double> omega) {
    auto m = std::make_unique<M>();
    m->SetContactMethod(ChContactMethod::NSC);
    m->SetChassisCollisionType(CollisionType::NONE);
    m->SetChassisFixed(false);
    m->SetTireType(TireModelType::TMEASY);
    m->SetInitPosition(ChCoordsys<>(ChVector3d(0, 0, z), QUNIT));
    m->SetInitFwdVel(8);
    m->SetInitWheelAngVel(omega);
    options(*m);
    m->Initialize();
    return m;
}

template <class M, class F>
static void run(int variant, const std::string& label, F options) {
    double height = std::numeric_limits<double>::infinity();
    std::vector<double> omega;
    {
        auto m = build<M>(options, 1, {0, 0, 0, 0});
        for (auto& axle : m->GetVehicle().GetAxles())
            for (int side = 0; side < 2; side++) {
                auto& wheel = *axle->GetWheels()[side];
                const double r = wheel.GetTire()->GetRadius();
                height = std::min(height, wheel.GetSpindle()->GetPos().z() - r);
                omega.push_back(std::round(8 / r * 1000) / 1000);
            }
    }
    const double z = std::round((1 - height) * 1000) / 1000;
    auto m = build<M>(options, z, omega);
    auto& v = m->GetVehicle();
    auto* sys = v.GetSystem();
    for (auto& axle : v.GetAxles()) {
        const auto frame = ChVector3d(0, 0, z) + axle->m_suspension->GetRelPosition();
        unit_arms(*axle->m_suspension, *v.GetChassis(), frame);
        unit_universals(*axle->m_suspension, *v.GetChassis(), frame);
    }
    sys->GetSolver()->AsIterative()->SetMaxIterations(20000);
    RigidTerrain terrain(sys);
    auto mat = chrono_types::make_shared<ChContactMaterialNSC>();
    mat->SetFriction(0.9f);
    terrain.AddPatch(mat, ChCoordsys<>(ChVector3d(0, 0, 0), QUNIT), 200, 200);
    terrain.Initialize();

    std::shared_ptr<ChFunction> command;
    for (auto& link : sys->GetLinks()) {
        if (auto motor = std::dynamic_pointer_cast<ChLinkMotorRotationAngle>(link))
            command = motor->GetAngleFunction();
        if (auto rack = std::dynamic_pointer_cast<ChLinkLockLinActuator>(link))
            command = rack->GetActuatorFunction();
    }
    if (!command)
        throw std::runtime_error("no steering actuator");
    std::vector<std::shared_ptr<ChBody>> bodies;
    double mass = 0;
    for (auto& b : sys->GetBodies())
        if (!b->IsFixed()) {
            bodies.push_back(b);
            mass += b->GetMass();
        }
    std::vector<std::shared_ptr<ChTMeasyTire>> tires;
    for (auto& axle : v.GetAxles())
        for (auto& wheel : axle->GetWheels())
            tires.push_back(std::dynamic_pointer_cast<ChTMeasyTire>(wheel->GetTire()));
    const auto& shafts = sys->GetShafts();
    std::fprintf(rows, "%d,-1,%zu,%zu,%zu,%.17g,%.17g,%.17g,%.17g,%.17g", variant, bodies.size(), shafts.size(), tires.size(), z,
                 omega[0], omega[2], m->m_tire_mass, mass);
    for (auto& b : bodies) {
        std::fprintf(rows, ",%.17g", b->GetMass());
        std::fprintf(names, "%s body %s\n", label.c_str(), b->GetName().c_str());
    }
    for (auto& s : shafts) {
        std::fprintf(rows, ",%.17g", s->GetInertia());
        std::fprintf(names, "%s shaft %s %g\n", label.c_str(), s->GetName().c_str(), s->GetInertia());
    }
    std::fprintf(rows, "\n");
    auto power = v.GetPowertrainAssembly();
    double last = 0;
    for (int i = 0; i <= 240; i++) {
        const double t = sys->GetChTime();
        if (i % 20 == 0) {
            std::fprintf(rows, "%d,%d,%.17g,%.17g,%.17g,%.17g", variant, i, t, last, command->GetVal(t), command->GetDer(t));
            if (power)
                std::fprintf(rows, ",%d,%.17g,%.17g,%.17g,%.17g", power->GetTransmission()->GetCurrentGear(),
                             power->GetEngine()->GetMotorSpeed(), power->GetEngine()->GetOutputMotorshaftTorque(),
                             power->GetTransmission()->GetOutputMotorshaftSpeed(),
                             power->GetTransmission()->GetOutputDriveshaftTorque());
            else
                std::fprintf(rows, ",0,0,0,0,0");
            std::fprintf(rows, ",%.17g", v.GetDriveline()->GetOutputDriveshaftSpeed());
            for (auto& b : bodies) {
                const auto p = b->GetPos();
                const auto q = b->GetRot();
                const auto u = b->GetPosDt();
                const auto w = b->GetAngVelParent();
                for (double x : {p.x(), p.y(), p.z(), q.e0(), q.e1(), q.e2(), q.e3(), u.x(), u.y(), u.z(), w.x(), w.y(), w.z()})
                    std::fprintf(rows, ",%.17g", x);
            }
            for (auto& s : shafts)
                std::fprintf(rows, ",%.17g,%.17g", s->GetPos(), s->GetPosDt());
            for (auto& tire : tires) {
                ChVector2d dahl;
                tire->GetInternalStates(dahl);
                ChCoordsys<> frame;
                const auto f = tire->ReportTireForceLocal(&terrain, frame);
                for (double x : {dahl[0], dahl[1], f.force.x(), f.force.y(), f.force.z(), f.moment.x(), f.moment.y(), f.moment.z()})
                    std::fprintf(rows, ",%.17g", x);
            }
            for (auto& axle : v.GetAxles())
                for (auto& b : {axle->m_brake_left, axle->m_brake_right})
                    std::fprintf(rows, ",%.17g", b ? b->GetBrakeTorque() / max_torque(*b) : 0);
            std::fprintf(rows, "\n");
        }
        if (i == 240)
            break;
        DriverInputs in;
        in.m_throttle = t < 0.1595 ? 0.5 : 0;
        in.m_steering = t > 0.0795 && t < 0.1795 ? 0.4 * std::sin(CH_2PI * 10 * (t - 0.08)) : 0;
        in.m_braking = t < 0.1595 ? 0 : 0.5;
        in.m_clutch = 0;
        terrain.Synchronize(t);
        m->Synchronize(t, in, terrain);
        terrain.Advance(1e-3);
        m->Advance(1e-3);
        last = t;
    }
}

int main(int, char** argv) {
    const std::string out = argv[1];
    rows = std::fopen((out + "/wrappers.csv").c_str(), "w");
    names = std::fopen((out + "/names.txt").c_str(), "w");
    if (!rows || !names)
        return 1;
    run<sedan::Sedan>(0, "Sedan", [](auto& m) { m.SetBrakeType(BrakeType::SIMPLE); });
    run<bmw::BMW_E90>(1, "BMW_E90", [](auto& m) { m.SetBrakeType(BrakeType::SHAFTS); });
    run<artcar::ARTcar>(2, "ARTcar", [](auto&) {});
    run<gclass::G500>(3, "G500", [](auto& m) {
        m.SetBrakeType(BrakeType::SHAFTS);
        m.SetEngineType(EngineModelType::SHAFTS);
        m.SetTransmissionType(TransmissionModelType::AUTOMATIC_SHAFTS);
    });
    run<gator::Gator>(4, "Gator", [](auto& m) { m.SetBrakeType(BrakeType::SIMPLE); });
    run<citybus::CityBus>(5, "CityBus", [](auto& m) { m.SetBrakeType(BrakeType::SIMPLE); });
    run<jeep::Cherokee>(6, "Cherokee", [](auto& m) { m.SetBrakeType(BrakeType::SHAFTS); });
    return std::fclose(rows) || std::fclose(names);
}
CPP
models="$root/src/chrono_models/vehicle"
flags=(-std=c++17 -O1 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -fno-access-control -I"$here" -I"$root/src"
    -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" -isystem "$eigen")
sources=("$tmp/main.cpp")
libraries=(-lChrono_vehicle -lChrono_core -ldl)
if [ -e "$build/lib/libChronoModels_vehicle.so" ]; then
    libraries=(-lChronoModels_vehicle "${libraries[@]}")
else
    flags+=(-DCH_API_COMPILE_MODELS)
    while IFS= read -r file; do sources+=("$file"); done < <(
        find "$models"/{sedan,bmw,artcar,gclass,gator,citybus,jeep} -name '*.cpp' ! -name '*AIDriver*' | sort)
fi
printf '%s\n' "${sources[@]}" |
    xargs -P 4 -I{} sh -c 'out=$1/$(basename "$2" .cpp).o; shift 2; exec "$@" -o "$out"' _ "$tmp" {} \
        "${CXX:-$compiler}" "${flags[@]}" -c {}
"${CXX:-$compiler}" "$tmp"/*.o -L"$build/lib" -Wl,-rpath,"$build/lib" "${libraries[@]}" -o "$tmp/reference"
"$tmp/reference" "$out" > "$tmp/log"
