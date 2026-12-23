#!/usr/bin/env bash
# Usage: bash models-tracked-powertrain.sh BUILD OUT
# Reads the engine and transmission classes of the M113 and Marder models (chrono_models/vehicle) and writes into
# OUT:
#  - powertrain.tsv: their parameters, as the JSON keys of the templates EngineSimple, EngineSimpleMap,
#    EngineShafts, AutomaticTransmissionSimpleMap and AutomaticTransmissionShafts (see models-doc.h for the
#    columns). The simple-map classes are read after Initialize; engine and shift speeds of the map and shafts
#    templates are in RPM, as the templates read them. This is rust/src/vehicle_models/tracked-powertrain.tsv.
#  - sweep.csv: each simple engine and simple-map transmission pair (EngineSimple with
#    AutomaticTransmissionSimple, EngineSimpleMap with AutomaticTransmissionSimpleMap) in a ChPowertrainAssembly
#    on the sweep of models-powertrain.h, then two rows on each side of every shift point, and for a simple engine
#    two rows on each side of the speed of maximum power and of the cutoff speed. Columns: variant (0
#    M113 simple, 1 M113 map, 2 Marder simple, 3 Marder map), step, drive mode (0 forward, 1 neutral, 2 reverse),
#    throttle, driveshaft speed [rad/s], then after Synchronize: gear, gear ratio, motorshaft speed [rad/s],
#    engine torque [N.m] and driveshaft torque [N.m].
#  - shafts.csv: the shaft classes, one row each: variant (0 M113_EngineShafts, 1 M113_AutomaticTransmissionShafts,
#    2 Marder_EngineShafts, 3 Marder_AutomaticTransmissionShafts, and for the wheeled models 4 HMMWV_EngineShafts,
#    5 HMMWV_AutomaticTransmissionShafts, 6 mrole_EngineShafts, 7 mrole_AutomaticTransmissionShafts), then for an engine the motor block and
#    motorshaft inertias [kg.m2], the torque map point count and points (speed [rad/s], torque [N.m]) and the
#    losses map likewise; for a transmission the block, input shaft, motorshaft and driveshaft inertias, the
#    reverse ratio, the forward ratio count and ratios, the upshift and downshift speeds [RPM], the shift latency
#    [s], and the torque converter capacity factor and torque ratio maps as counts and points.
#  - roundtrip.csv: per variant, the largest difference, relative to max(1, |value|), between the class and the C++
#    JSON template built from the description (sweep rows for the pairs, the numbers of shafts.csv for the rest).
# The program reads private members of the compiled objects, so it is built with -fno-access-control. The build
# needs Chrono_vehicle; the model sources are compiled here.
set -euo pipefail
here=$(dirname "$(realpath "$0")")
build=$(realpath "${1:?Provide the Chrono build directory with Chrono_vehicle}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/models-tracked-powertrain.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <fstream>
#include <iostream>
#include <stdexcept>
#include "models-doc.h"
#include "models-powertrain.h"

#include "chrono_vehicle/powertrain/AutomaticTransmissionShafts.h"
#include "chrono_vehicle/powertrain/AutomaticTransmissionSimpleMap.h"
#include "chrono_vehicle/powertrain/EngineShafts.h"
#include "chrono_vehicle/powertrain/EngineSimple.h"
#include "chrono_vehicle/powertrain/EngineSimpleMap.h"
#include "chrono_models/vehicle/m113/powertrain/M113_AutomaticTransmissionShafts.h"
#include "chrono_models/vehicle/m113/powertrain/M113_AutomaticTransmissionSimple.h"
#include "chrono_models/vehicle/m113/powertrain/M113_AutomaticTransmissionSimpleMap.h"
#include "chrono_models/vehicle/m113/powertrain/M113_EngineShafts.h"
#include "chrono_models/vehicle/m113/powertrain/M113_EngineSimple.h"
#include "chrono_models/vehicle/m113/powertrain/M113_EngineSimpleMap.h"
#include "chrono_models/vehicle/marder/powertrain/Marder_AutomaticTransmissionShafts.h"
#include "chrono_models/vehicle/marder/powertrain/Marder_AutomaticTransmissionSimple.h"
#include "chrono_models/vehicle/marder/powertrain/Marder_AutomaticTransmissionSimpleMap.h"
#include "chrono_models/vehicle/marder/powertrain/Marder_EngineShafts.h"
#include "chrono_models/vehicle/marder/powertrain/Marder_EngineSimple.h"
#include "chrono_models/vehicle/marder/powertrain/Marder_EngineSimpleMap.h"
#include "chrono_models/vehicle/hmmwv/powertrain/HMMWV_AutomaticTransmissionShafts.h"
#include "chrono_models/vehicle/hmmwv/powertrain/HMMWV_EngineShafts.h"
#include "chrono_models/vehicle/mrole/powertrain/mrole_AutomaticTransmissionShafts.h"
#include "chrono_models/vehicle/mrole/powertrain/mrole_EngineShafts.h"

using namespace chrono;
using namespace chrono::vehicle;
using namespace modelpower;
using Values = std::vector<double>;

static Doc simple_engine(const std::string& vehicle, const std::string& name, ChEngineSimple& e) {
    Doc d;
    modeldoc::header(d, vehicle, name, "Engine", "EngineSimple");
    d.n("Maximum Engine Torque", e.GetMaxTorque());
    d.n("Maximum Engine Power", e.GetMaxPower());
    d.n("Maximum Engine Speed", e.GetMaxSpeed());
    return d;
}

// The points of a map that a class fills in a setter, speeds in rad/s.
template <typename F>
static std::vector<std::pair<double, double>> table(F fill) {
    auto map = chrono_types::make_shared<ChFunctionInterp>();
    fill(map);
    std::vector<std::pair<double, double>> p;
    for (auto& [x, y] : map->GetTable())
        p.push_back({x, y});
    return p;
}
static std::vector<std::pair<double, double>> scaled(std::vector<std::pair<double, double>> p, double s) {
    for (auto& q : p)
        q.first /= s;
    return p;
}
static void put_table(Values& v, const std::vector<std::pair<double, double>>& p) {
    v.push_back(p.size());
    for (auto& [x, y] : p)
        v.insert(v.end(), {x, y});
}

static Values engine_values(ChEngineShafts& e) {
    Values v{e.GetMotorBlockInertia(), e.GetMotorshaftInertia()};
    put_table(v, table([&](auto& m) { e.SetEngineTorqueMap(m); }));
    put_table(v, table([&](auto& m) { e.SetEngineLossesMap(m); }));
    return v;
}

static Doc shafts_engine(const std::string& vehicle, const std::string& name, ChEngineShafts& e) {
    Doc d;
    modeldoc::header(d, vehicle, name, "Engine", "EngineShafts");
    d.n("Motor Block Inertia", e.GetMotorBlockInertia());
    d.n("Motorshaft Inertia", e.GetMotorshaftInertia());
    d.t("Torque Map", scaled(table([&](auto& m) { e.SetEngineTorqueMap(m); }), rpm));
    d.t("Losses Map", scaled(table([&](auto& m) { e.SetEngineLossesMap(m); }), rpm));
    return d;
}

static Values transmission_values(ChAutomaticTransmissionShafts& t) {
    std::vector<double> fwd;
    double rev = 0;
    t.SetGearRatios(fwd, rev);
    Values v{t.GetTransmissionBlockInertia(), t.GetIngearShaftInertia(), t.GetMotorshaftInertia(), t.GetDriveshaftInertia(),
             rev, double(fwd.size())};
    v.insert(v.end(), fwd.begin(), fwd.end());
    v.insert(v.end(), {t.GetUpshiftRPM(), t.GetDownshiftRPM(), t.m_gear_shift_latency});
    put_table(v, table([&](auto& m) { t.SetTorqueConverterCapacityFactorMap(m); }));
    put_table(v, table([&](auto& m) { t.SetTorqeConverterTorqueRatioMap(m); }));
    return v;
}

static Doc shafts_transmission(const std::string& vehicle, const std::string& name, ChAutomaticTransmissionShafts& t) {
    std::vector<double> fwd;
    double rev = 0;
    t.SetGearRatios(fwd, rev);
    Doc d;
    modeldoc::header(d, vehicle, name, "Transmission", "AutomaticTransmissionShafts");
    d.n("Transmission Block Inertia", t.GetTransmissionBlockInertia());
    d.n("Input Shaft Inertia", t.GetIngearShaftInertia());
    d.n("Motorshaft Inertia", t.GetMotorshaftInertia());
    d.n("Driveshaft Inertia", t.GetDriveshaftInertia());
    d.t("Torque Converter|Capacity Factor Map", table([&](auto& m) { t.SetTorqueConverterCapacityFactorMap(m); }));
    d.t("Torque Converter|Torque Ratio Map", table([&](auto& m) { t.SetTorqeConverterTorqueRatioMap(m); }));
    d.n("Gear Box|Reverse Gear Ratio", rev);
    d.v("Gear Box|Forward Gear Ratios", fwd);
    d.n("Gear Box|Upshift RPM", t.GetUpshiftRPM());
    d.n("Gear Box|Downshift RPM", t.GetDownshiftRPM());
    d.n("Gear Box|Shift Latency", t.m_gear_shift_latency);
    return d;
}

static double values_difference(const Values& a, const Values& b) {
    double worst = a.size() == b.size() ? 0 : 1e300;
    for (size_t i = 0; i < a.size() && i < b.size(); i++)
        worst = std::max(worst, std::abs(a[i] - b[i]) / std::max(1.0, std::abs(b[i])));
    return worst;
}

int main(int, char** argv) {
    const std::string dir = argv[1];
    std::ofstream tsv(dir + "/powertrain.tsv"), sweep_csv(dir + "/sweep.csv"), shafts(dir + "/shafts.csv"),
        trip(dir + "/roundtrip.csv");
    shafts << std::setprecision(17);
    trip << std::setprecision(17);
    const std::string ej = dir + "/engine.json", tj = dir + "/transmission.json";
    int variant = 0;
    // A simple engine (EngineSimple or EngineSimpleMap) and a simple-map gearbox on the sweep and the shift probe.
    auto pair = [&](const std::string& vehicle, auto make_engine, auto make_gearbox, const std::string& en,
                    const std::string& tn) {
        auto e = make_engine();
        auto t = make_gearbox();
        e->Initialize(nullptr);
        t->Initialize(nullptr);
        double max_speed;
        Doc de;
        if (auto s = std::dynamic_pointer_cast<ChEngineSimple>(e)) {
            de = simple_engine(vehicle, en, *s);
            max_speed = s->GetMaxSpeed();
        } else {
            auto m = std::dynamic_pointer_cast<ChEngineSimpleMap>(e);
            de = engine(vehicle, en, *m);
            max_speed = m->GetMaxEngineSpeed();
        }
        Doc dt = transmission(vehicle, tn, *t);
        // A gearbox with one forward gear never shifts: Initialize leaves its shift points empty, and the
        // description holds an empty list, which the C++ template reads.
        de.tsv(tsv);
        dt.tsv(tsv);
        std::ofstream(ej) << de.json();
        std::ofstream(tj) << dt.json();
        // Sweep to 1.1 times the engine speed of the last upshift, or for one gear to three times the speed at
        // which a simple engine reaches its maximum power, within the maximum engine speed.
        double limit = max_speed;
        if (!t->m_shift_points.empty())
            limit = 1.1 * t->m_shift_points.back().second;
        else if (auto s = std::dynamic_pointer_cast<ChEngineSimple>(e))
            limit = 3 * s->GetMaxPower() / s->GetMaxTorque();
        const double top = std::min(max_speed, limit) * t->m_gear_ratios.back();
        std::vector<Row> rows = sweep(top), shift = probe(*t);
        rows.insert(rows.end(), shift.begin(), shift.end());
        // A simple engine: two rows each side of the speed of maximum power and of the cutoff speed, in first gear.
        if (auto s = std::dynamic_pointer_cast<ChEngineSimple>(e))
            for (double speed : {s->GetMaxPower() / s->GetMaxTorque(), s->GetMaxSpeed()})
                for (double f : {1 - 1e-9, 1 + 1e-9})
                    for (int k = 0; k < 2; k++)
                        rows.push_back({0, 0.7, speed * f * t->m_gear_ratios[1]});
        const std::string a = run(variant, make_engine(), make_gearbox(), rows);
        std::shared_ptr<ChEngine> je;
        if (std::dynamic_pointer_cast<ChEngineSimple>(e))
            je = chrono_types::make_shared<EngineSimple>(ej);
        else
            je = chrono_types::make_shared<EngineSimpleMap>(ej);
        const std::string b = run(variant, je, chrono_types::make_shared<AutomaticTransmissionSimpleMap>(tj), rows);
        sweep_csv << a;
        trip << variant++ << ',' << vehicle << ',' << en << '+' << tn << ',' << difference(a, b) << '\n';
    };
    using namespace chrono::vehicle::m113;
    using namespace chrono::vehicle::marder;
    pair("m113", [] { return chrono_types::make_shared<M113_EngineSimple>("e"); },
         [] { return chrono_types::make_shared<M113_AutomaticTransmissionSimple>("t"); }, "M113_EngineSimple",
         "M113_AutomaticTransmissionSimple");
    pair("m113", [] { return chrono_types::make_shared<M113_EngineSimpleMap>("e"); },
         [] { return chrono_types::make_shared<M113_AutomaticTransmissionSimpleMap>("t"); }, "M113_EngineSimpleMap",
         "M113_AutomaticTransmissionSimpleMap");
    pair("marder", [] { return chrono_types::make_shared<Marder_EngineSimple>("e"); },
         [] { return chrono_types::make_shared<Marder_AutomaticTransmissionSimple>("t"); }, "Marder_EngineSimple",
         "Marder_AutomaticTransmissionSimple");
    pair("marder", [] { return chrono_types::make_shared<Marder_EngineSimpleMap>("e"); },
         [] { return chrono_types::make_shared<Marder_AutomaticTransmissionSimpleMap>("t"); }, "Marder_EngineSimpleMap",
         "Marder_AutomaticTransmissionSimpleMap");
    // The shaft classes: parameters, against the C++ templates built from the descriptions.
    int index = 0;
    auto engine_row = [&](const std::string& vehicle, ChEngineShafts& e, const std::string& name) {
        Doc d = shafts_engine(vehicle, name, e);
        d.tsv(tsv);
        std::ofstream(ej) << d.json();
        EngineShafts j(ej);
        const Values v = engine_values(e);
        shafts << index;
        for (double x : v)
            shafts << ',' << x;
        shafts << '\n';
        trip << variant++ << ',' << vehicle << ',' << name << ',' << values_difference(v, engine_values(j)) << '\n';
        index++;
    };
    auto gearbox_row = [&](const std::string& vehicle, ChAutomaticTransmissionShafts& t, const std::string& name) {
        Doc d = shafts_transmission(vehicle, name, t);
        d.tsv(tsv);
        std::ofstream(tj) << d.json();
        AutomaticTransmissionShafts j(tj);
        const Values v = transmission_values(t);
        shafts << index;
        for (double x : v)
            shafts << ',' << x;
        shafts << '\n';
        trip << variant++ << ',' << vehicle << ',' << name << ',' << values_difference(v, transmission_values(j)) << '\n';
        index++;
    };
    M113_EngineShafts me("e");
    M113_AutomaticTransmissionShafts mt("t");
    Marder_EngineShafts re("e");
    Marder_AutomaticTransmissionShafts rt("t");
    engine_row("m113", me, "M113_EngineShafts");
    gearbox_row("m113", mt, "M113_AutomaticTransmissionShafts");
    engine_row("marder", re, "Marder_EngineShafts");
    gearbox_row("marder", rt, "Marder_AutomaticTransmissionShafts");
    // Block of the shaft classes of the wheeled HMMWV and mrole models.
    hmmwv::HMMWV_EngineShafts he("e");
    hmmwv::HMMWV_AutomaticTransmissionShafts ht("t");
    mrole::mrole_EngineShafts oe("e");
    mrole::mrole_AutomaticTransmissionShafts ot("t");
    engine_row("hmmwv", he, "HMMWV_EngineShafts");
    gearbox_row("hmmwv", ht, "HMMWV_AutomaticTransmissionShafts");
    engine_row("mrole", oe, "mrole_EngineShafts");
    gearbox_row("mrole", ot, "mrole_AutomaticTransmissionShafts");
    std::remove(ej.c_str());
    std::remove(tj.c_str());
    if (!tsv || !sweep_csv || !shafts || !trip)
        throw std::runtime_error("failed to write the outputs");
}
CPP
models="$root/src/chrono_models/vehicle"
sources=()
for class in M113_EngineSimple M113_EngineSimpleMap M113_EngineShafts M113_AutomaticTransmissionSimple \
    M113_AutomaticTransmissionSimpleMap M113_AutomaticTransmissionShafts; do
    sources+=("$models/m113/powertrain/$class.cpp" "$models/marder/powertrain/${class/M113/Marder}.cpp")
done
for class in hmmwv/powertrain/HMMWV mrole/powertrain/mrole; do
    sources+=("$models/${class}_EngineShafts.cpp" "$models/${class}_AutomaticTransmissionShafts.cpp")
done
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -fno-access-control \
    -DCH_API_COMPILE_MODELS -I"$here" -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" \
    -isystem "$eigen" "$tmp/reference.cpp" "${sources[@]}" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$out" > "$tmp/log.txt"
