#!/usr/bin/env bash
# Usage: bash src/tests/rust/powertrain-queries.sh BUILD OUT (shared Chrono_core and Chrono_vehicle)
# Headerless OUT/queries.csv: the queries of the engine and transmission classes of
# Chrono::Vehicle, each pair built from its JSON file in a ChPowertrainAssembly.
# Pairs: 0 HMMWV_EngineShafts + HMMWV_AutomaticTransmissionShafts, 1 Sedan_EngineShafts +
# Sedan_ManualTransmissionShafts, 2 HMMWV_EngineSimpleMap + HMMWV_AutomaticTransmissionSimpleMap,
# 3 HMMWV_EngineSimple + HMMWV_AutomaticTransmissionSimpleCVT.
# Record 0, one per pair: 0, pair, engine template, transmission template, HasTorqueConverter
# (automatic) or -1, HasClutch (manual) or -1, then the parameters of the classes:
#  EngineShafts: motor block inertia, motorshaft inertia [kg m^2], torque map and losses map
#    (count, then speed [rad/s] and torque [N m] pairs);
#  EngineSimpleMap: GetMaxEngineSpeed [rad/s], zero-throttle and full-throttle maps (count, pairs);
#  EngineSimple: GetMaxTorque [N m], GetMaxPower [W], GetMaxSpeed [rad/s];
#  AutomaticTransmissionShafts: transmission block, ingear, motorshaft and driveshaft inertias,
#    GetUpshiftRPM, GetDownshiftRPM, GetGearShiftLatency [s], reverse ratio, forward count and
#    ratios, capacity factor map and torque ratio map (count, pairs);
#  ManualTransmissionShafts: the four inertias, GetClutchTorqueLimit [N m], reverse ratio,
#    forward count and ratios;
#  AutomaticTransmissionSimpleMap: reverse ratio, forward count and ratios;
#  AutomaticTransmissionSimpleCVT: efficiency, CVT ratio map (count, pairs; driveshaft speed in rad/s).
# Record 1, one per step of 1e-2 s (Synchronize, Advance and ChSystem::DoStepDynamics on a fixed
# chassis body, SPARSE_QR, Euler implicit linearized): 1, pair, step, time, throttle, clutch,
# driveshaft speed [rad/s], drive mode (0 forward, 1 neutral, 2 reverse; -1 manual), then after the
# step: gear, gear ratio, GetMotorSpeed, GetOutputMotorshaftTorque, engine GetChassisReactionTorque,
# GetTorqueConverterSlippage, GetTorqueConverterInputTorque, GetTorqueConverterOutputTorque,
# GetTorqueConverterOutputSpeed, GetOutputDriveshaftTorque, GetOutputMotorshaftSpeed and
# transmission GetChassisReactionTorque (speeds rad/s, torques N m; 0 for a query without meaning).
# Schedule: throttle ramps, a driveshaft speed ramp that changes sign; the automatic pairs go to
# reverse at 2 s, the simple ones through neutral (2.0 to 2.2 s) first; the manual pair shifts up at
# steps 85 and 120 and down at 175 and 200 with the clutch pressed around the first shifts. The shaft
# pairs never select neutral: when the fixture was written, the compiled ChShaftsGearbox took the
# ratio 1e20 there, which held the ingear shaft to the housing and, with SPARSE_QR, set the engine
# motorshaft speed to 0 within one step. The transmissions now remove the gearbox in neutral.
# The program reads private members, so it is built with -fno-access-control.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono build directory with Chrono_vehicle}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/queries.cpp" <<'CPP'
#include <cmath>
#include <iomanip>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

#include "chrono/physics/ChSystemNSC.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono_vehicle/ChPowertrainAssembly.h"
#include "chrono_vehicle/chassis/RigidChassis.h"
#include "chrono_vehicle/powertrain/AutomaticTransmissionShafts.h"
#include "chrono_vehicle/powertrain/AutomaticTransmissionSimpleCVT.h"
#include "chrono_vehicle/powertrain/AutomaticTransmissionSimpleMap.h"
#include "chrono_vehicle/powertrain/EngineShafts.h"
#include "chrono_vehicle/powertrain/EngineSimple.h"
#include "chrono_vehicle/powertrain/EngineSimpleMap.h"
#include "chrono_vehicle/powertrain/ManualTransmissionShafts.h"

using namespace chrono;
using namespace chrono::vehicle;

static std::string data;

static void map(const ChFunctionInterp& f) {
    const auto& t = f.GetTable();
    std::cout << ',' << t.size();
    for (const auto& [x, y] : t)
        std::cout << ',' << x << ',' << y;
}

static void ratios(ChTransmission& t) {
    std::vector<double> fwd;
    double rev;
    t.SetGearRatios(fwd, rev);
    std::cout << ',' << rev << ',' << fwd.size();
    for (double r : fwd)
        std::cout << ',' << r;
}

static void params(ChEngine& e) {
    if (auto s = dynamic_cast<ChEngineShafts*>(&e)) {
        std::cout << ',' << s->GetMotorBlockInertia() << ',' << s->GetMotorshaftInertia();
        auto torque = chrono_types::make_shared<ChFunctionInterp>();
        auto losses = chrono_types::make_shared<ChFunctionInterp>();
        s->SetEngineTorqueMap(torque);
        s->SetEngineLossesMap(losses);
        map(*torque);
        map(*losses);
    } else if (auto m = dynamic_cast<ChEngineSimpleMap*>(&e)) {
        ChFunctionInterp zero, full;
        m->SetEngineTorqueMaps(zero, full);
        std::cout << ',' << m->GetMaxEngineSpeed();
        map(zero);
        map(full);
    } else if (auto p = dynamic_cast<ChEngineSimple*>(&e)) {
        std::cout << ',' << p->GetMaxTorque() << ',' << p->GetMaxPower() << ',' << p->GetMaxSpeed();
    }
}

static void params(ChTransmission& t) {
    if (auto a = dynamic_cast<ChAutomaticTransmissionShafts*>(&t)) {
        std::cout << ',' << a->GetTransmissionBlockInertia() << ',' << a->GetIngearShaftInertia() << ','
                  << a->GetMotorshaftInertia() << ',' << a->GetDriveshaftInertia() << ',' << a->GetUpshiftRPM() << ','
                  << a->GetDownshiftRPM() << ',' << a->GetGearShiftLatency(0);
        ratios(t);
        auto capacity = chrono_types::make_shared<ChFunctionInterp>();
        auto ratio = chrono_types::make_shared<ChFunctionInterp>();
        a->SetTorqueConverterCapacityFactorMap(capacity);
        a->SetTorqeConverterTorqueRatioMap(ratio);
        map(*capacity);
        map(*ratio);
    } else if (auto m = dynamic_cast<ChManualTransmissionShafts*>(&t)) {
        std::cout << ',' << m->GetTransmissionBlockInertia() << ',' << m->GetIngearShaftInertia() << ','
                  << m->GetMotorshaftInertia() << ',' << m->GetDriveshaftInertia() << ',' << m->GetClutchTorqueLimit();
        ratios(t);
    } else if (dynamic_cast<ChAutomaticTransmissionSimpleMap*>(&t)) {
        ratios(t);
    } else if (auto c = dynamic_cast<ChAutomaticTransmissionSimpleCVT*>(&t)) {
        std::cout << ',' << c->m_efficiency;
        map(c->m_cvt_gear_ratios);
    }
}

struct Step {
    double throttle, clutch, speed;
    int mode;   // automatic: 0 forward, 1 neutral, 2 reverse
    int shift;  // manual: +1 ShiftUp, -1 ShiftDown before Synchronize
};

static std::vector<Step> schedule(bool manual, bool shafts) {
    std::vector<Step> s;
    for (int i = 0; i < 260; i++) {
        double t = 0.01 * i;
        Step r{0, 0, 0, 0, 0};
        r.throttle = t < 0.1 ? 0 : t < 0.6 ? (t - 0.1) / 0.5 : t < 1.6 ? 1 : t < 2.0 ? 0.3 : 0.8;
        r.speed = t < 0.3 ? 0 : t < 1.6 ? 40 * (t - 0.3) : t < 2.0 ? 52 - 120 * (t - 1.6) : -6;
        if (manual) {
            r.mode = -1;
            r.clutch = (t >= 0.8 && t < 0.9) || (t >= 1.7 && t < 1.8) ? 1 : 0;
            if (i == 85 || i == 120)
                r.shift = 1;
            if (i == 175)
                r.shift = -1;
            if (i == 200)
                r.shift = -1;
        } else if (shafts) {
            r.mode = t >= 2.0 ? 2 : 0;
        } else {
            r.mode = t >= 2.0 && t < 2.2 ? 1 : t >= 2.2 ? 2 : 0;
        }
        s.push_back(r);
    }
    return s;
}

static void run(int pair, std::shared_ptr<ChEngine> e, std::shared_ptr<ChTransmission> t) {
    ChSystemNSC sys;
    sys.SetSolverType(ChSolver::Type::SPARSE_QR);
    sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
    auto chassis = chrono_types::make_shared<RigidChassis>(data + "hmmwv/chassis/HMMWV_Chassis.json");
    chassis->m_body = chrono_types::make_shared<ChBodyAuxRef>();
    chassis->m_body->SetFixed(true);
    sys.Add(chassis->m_body);
    auto p = chrono_types::make_shared<ChPowertrainAssembly>(e, t);
    p->Initialize(chassis);
    std::cout << 0 << ',' << pair << ',' << e->GetTemplateName() << ',' << t->GetTemplateName();
    auto at = std::dynamic_pointer_cast<ChAutomaticTransmission>(t);
    auto mt = std::dynamic_pointer_cast<ChManualTransmission>(t);
    std::cout << ',' << (at ? int(at->HasTorqueConverter()) : -1) << ',' << (mt ? int(mt->HasClutch()) : -1);
    params(*e);
    params(*t);
    std::cout << '\n';
    const double dt = 0.01;
    int step = 0;
    for (const Step& r : schedule(mt != nullptr, std::dynamic_pointer_cast<ChEngineShafts>(e) != nullptr)) {
        double time = sys.GetChTime();
        if (at)
            at->SetDriveMode(r.mode == 0   ? ChAutomaticTransmission::DriveMode::FORWARD
                             : r.mode == 1 ? ChAutomaticTransmission::DriveMode::NEUTRAL
                                           : ChAutomaticTransmission::DriveMode::REVERSE);
        if (mt && r.shift > 0)
            mt->ShiftUp();
        if (mt && r.shift < 0)
            mt->ShiftDown();
        DriverInputs in{0, r.throttle, 0, r.clutch};
        p->Synchronize(time, in, r.speed);
        p->Advance(dt);
        sys.DoStepDynamics(dt);
        std::cout << 1 << ',' << pair << ',' << step++ << ',' << time << ',' << r.throttle << ',' << r.clutch << ','
                  << r.speed << ',' << r.mode << ',' << t->GetCurrentGear() << ',' << t->m_current_gear_ratio << ','
                  << e->GetMotorSpeed() << ',' << e->GetOutputMotorshaftTorque() << ','
                  << e->GetChassisReactionTorque();
        if (at)
            std::cout << ',' << at->GetTorqueConverterSlippage() << ',' << at->GetTorqueConverterInputTorque() << ','
                      << at->GetTorqueConverterOutputTorque() << ',' << at->GetTorqueConverterOutputSpeed();
        else
            std::cout << ",0,0,0,0";
        std::cout << ',' << t->GetOutputDriveshaftTorque() << ',' << t->GetOutputMotorshaftSpeed() << ','
                  << t->GetChassisReactionTorque() << '\n';
    }
}

int main(int, char** argv) {
    data = std::string(argv[1]) + "/data/vehicle/";
    std::cout << std::setprecision(17);
    run(0, chrono_types::make_shared<EngineShafts>(data + "hmmwv/powertrain/HMMWV_EngineShafts.json"),
        chrono_types::make_shared<AutomaticTransmissionShafts>(data +
                                                               "hmmwv/powertrain/HMMWV_AutomaticTransmissionShafts.json"));
    run(1, chrono_types::make_shared<EngineShafts>(data + "sedan/powertrain/Sedan_EngineShafts.json"),
        chrono_types::make_shared<ManualTransmissionShafts>(data + "sedan/powertrain/Sedan_ManualTransmissionShafts.json"));
    run(2, chrono_types::make_shared<EngineSimpleMap>(data + "hmmwv/powertrain/HMMWV_EngineSimpleMap.json"),
        chrono_types::make_shared<AutomaticTransmissionSimpleMap>(
            data + "hmmwv/powertrain/HMMWV_AutomaticTransmissionSimpleMap.json"));
    run(3, chrono_types::make_shared<EngineSimple>(data + "hmmwv/powertrain/HMMWV_EngineSimple.json"),
        chrono_types::make_shared<AutomaticTransmissionSimpleCVT>(
            data + "hmmwv/powertrain/HMMWV_AutomaticTransmissionSimpleCVT.json"));
}
CPP
"${CXX:-$compiler}" -std=c++17 -O1 -g0 -fno-access-control -I"$root/src" -I"$root/src/chrono/collision/bullet" \
    -I"$build" -isystem "$eigen" "$out/queries.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle \
    -lChrono_core -o "$out/queries"
"$out/queries" "$root" | grep -v "^Loaded JSON" > "$out/queries.csv"
