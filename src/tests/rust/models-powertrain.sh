#!/usr/bin/env bash
# Usage: bash models-powertrain.sh BUILD OUT
# Reads the EngineSimpleMap, EngineSimple and AutomaticTransmissionSimpleMap
# classes of the ARTcar, BMW E90, CityBus, FEDA, Gator, G500, Generic, HMMWV,
# Jeep Cherokee and Sedan models, then of the Kraz, MTV and Unimog U401 models,
# and the EngineShafts and AutomaticTransmissionShafts classes of the Duro and
# FMTV (chrono_models/vehicle), and writes into OUT:
#  - models.tsv: their parameters after Initialize, as the JSON keys of the
#    templates EngineSimpleMap, EngineSimple and AutomaticTransmissionSimpleMap
#    (see models-doc.h for the columns). Map speeds are in RPM, as the
#    templates read them; the EngineSimple speed is in rad/s. This is
#    rust/src/vehicle_models/powertrain.tsv.
#  - powertrain.csv: each engine and transmission pair in a ChPowertrainAssembly
#    on a prescribed sweep of drive mode, throttle and driveshaft speed.
#    Columns: variant (the pairs in the order of main, from 0), step, drive mode (0
#    forward, 1 neutral, 2 reverse), throttle, driveshaft speed [rad/s], then
#    after Synchronize: gear, gear ratio, motorshaft speed [rad/s], engine
#    torque [N.m] and driveshaft torque [N.m].
#    The pairs of the HMMWV, MAN, mrole and UAZBUS models follow in one
#    block, and last HMMWV_EngineSimple with HMMWV_AutomaticTransmissionSimpleCVT,
#    whose description holds the knots of the CVT ratio (driveshaft speeds in
#    rad/s, as the template reads them); its sweep adds rows 1e-9 (relative)
#    on each side of both knots in forward and reverse.
#  - shift.csv: the same columns with the engine speed 1e-9 (relative) below and
#    above each upshift point, then above and below each downshift point (no
#    rows for the one-gear boxes and the CVT).
#  - shafts.csv: the EngineShafts and AutomaticTransmissionShafts classes of
#    the Duro and FMTV, one row each: index (0 Duro_EngineShafts, 1
#    Duro_AutomaticTransmissionShafts, 2 FMTV_EngineShafts, 3
#    FMTV_AutomaticTransmissionShafts, 4 FMTV_AutomaticTransmissionShafts with
#    the capacity factor map of the C++ JSON template read from
#    data/vehicle/mtv/powertrain/FMTV_AutomaticTransmissionShafts.json), then
#    the numbers of engine_values and transmission_values of
#    models-powertrain.h. The class fills its capacity factor map, documented
#    as a function of the speed ratio, with an engine torque map in rad/s; the
#    description of FMTV_AutomaticTransmissionShafts holds the map of the data
#    file and a compiled row (models-doc.h) the map of the class, and its round
#    trip compares row 4. Their descriptions, in the
#    EngineShafts and AutomaticTransmissionShafts templates, follow the pairs
#    in models.tsv.
#    Rows 5 and 6: Generic_EngineShafts and Generic_AutomaticTransmissionShafts,
#    row 7 Generic_ManualTransmissionShafts (inertias, gears and clutch torque
#    limit, see main), whose descriptions go to generic-powertrain.tsv
#    (rust/src/vehicle_models/generic-powertrain.tsv).
#  - roundtrip.csv: per variant, the largest difference, relative to
#    max(1, |value|), between the rows of the classes and the rows of the C++
#    JSON templates built from the exported keys; the shaft classes follow
#    the pairs.
# The program reads private members of the compiled objects, so it is built
# with -fno-access-control. The build needs Chrono_vehicle; the model sources
# are compiled here.
set -euo pipefail
here=$(dirname "$(realpath "$0")")
build=$(realpath "${1:?Provide the Chrono build directory with Chrono_vehicle}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/models-powertrain.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <set>
#include <sstream>
#include "models-doc.h"
#include "models-powertrain.h"

#include "chrono_vehicle/ChPowertrainAssembly.h"
#include "chrono_vehicle/powertrain/AutomaticTransmissionShafts.h"
#include "chrono_vehicle/powertrain/AutomaticTransmissionSimpleMap.h"
#include "chrono_vehicle/powertrain/EngineShafts.h"
#include "chrono_vehicle/powertrain/EngineSimple.h"
#include "chrono_vehicle/powertrain/EngineSimpleMap.h"
#include "chrono_models/vehicle/artcar/ARTcar_AutomaticTransmissionSimpleMap.h"
#include "chrono_models/vehicle/artcar/ARTcar_EngineSimpleMap.h"
#include "chrono_models/vehicle/bmw/BMW_E90_AutomaticTransmissionSimpleMap.h"
#include "chrono_models/vehicle/bmw/BMW_E90_EngineSimpleMap.h"
#include "chrono_models/vehicle/citybus/CityBus_AutomaticTransmissionSimpleMap.h"
#include "chrono_models/vehicle/citybus/CityBus_EngineSimpleMap.h"
#include "chrono_models/vehicle/feda/FEDA_AutomaticTransmissionSimpleMap.h"
#include "chrono_models/vehicle/feda/FEDA_EngineSimpleMap.h"
#include "chrono_models/vehicle/gator/Gator_AutomaticTransmissionSimple.h"
#include "chrono_models/vehicle/gator/Gator_AutomaticTransmissionSimpleMap.h"
#include "chrono_models/vehicle/gator/Gator_EngineSimple.h"
#include "chrono_models/vehicle/gator/Gator_EngineSimpleMap.h"
#include "chrono_models/vehicle/gclass/G500_AutomaticTransmissionSimpleMap.h"
#include "chrono_models/vehicle/gclass/G500_EngineSimpleMap.h"
#include "chrono_models/vehicle/generic/powertrain/Generic_AutomaticTransmissionSimpleMap.h"
#include "chrono_models/vehicle/generic/powertrain/Generic_EngineSimple.h"
#include "chrono_models/vehicle/generic/powertrain/Generic_EngineSimpleMap.h"
#include "chrono_models/vehicle/hmmwv/powertrain/HMMWV_AutomaticTransmissionSimpleMap.h"
#include "chrono_models/vehicle/hmmwv/powertrain/HMMWV_EngineSimpleMap.h"
#include "chrono_models/vehicle/jeep/Cherokee_AutomaticTransmissionSimpleMap.h"
#include "chrono_models/vehicle/jeep/Cherokee_EngineSimpleMap.h"
#include "chrono_models/vehicle/sedan/Sedan_AutomaticTransmissionSimpleMap.h"
#include "chrono_models/vehicle/sedan/Sedan_EngineSimpleMap.h"
#include "chrono_models/vehicle/duro/Duro_AutomaticTransmissionShafts.h"
#include "chrono_models/vehicle/duro/Duro_EngineShafts.h"
#include "chrono_models/vehicle/kraz/Kraz_tractor_AutomaticTransmissionSimpleMap.h"
#include "chrono_models/vehicle/kraz/Kraz_tractor_EngineSimpleMap.h"
#include "chrono_models/vehicle/mtv/powertrain/FMTV_AutomaticTransmissionShafts.h"
#include "chrono_models/vehicle/mtv/powertrain/FMTV_AutomaticTransmissionSimple.h"
#include "chrono_models/vehicle/mtv/powertrain/FMTV_AutomaticTransmissionSimpleMap.h"
#include "chrono_models/vehicle/mtv/powertrain/FMTV_EngineShafts.h"
#include "chrono_models/vehicle/generic/powertrain/Generic_EngineShafts.h"
#include "chrono_models/vehicle/generic/powertrain/Generic_AutomaticTransmissionShafts.h"
#include "chrono_models/vehicle/generic/powertrain/Generic_ManualTransmissionShafts.h"
#include "chrono_vehicle/powertrain/ManualTransmissionShafts.h"
#include "chrono_models/vehicle/mtv/powertrain/FMTV_EngineSimple.h"
#include "chrono_models/vehicle/mtv/powertrain/FMTV_EngineSimpleMap.h"
#include "chrono_models/vehicle/unimog/U401_AutomaticTransmissionSimpleMap.h"
#include "chrono_models/vehicle/unimog/U401_EngineSimpleMap.h"
#include "chrono_models/vehicle/hmmwv/powertrain/HMMWV_EngineSimple.h"
#include "chrono_models/vehicle/hmmwv/powertrain/HMMWV_AutomaticTransmissionSimpleCVT.h"
#include "chrono_vehicle/powertrain/AutomaticTransmissionSimpleCVT.h"
#include "chrono_models/vehicle/man/powertrain/MAN_5t_AutomaticTransmissionSimple.h"
#include "chrono_models/vehicle/man/powertrain/MAN_5t_AutomaticTransmissionSimpleMap.h"
#include "chrono_models/vehicle/man/powertrain/MAN_5t_EngineSimple.h"
#include "chrono_models/vehicle/man/powertrain/MAN_5t_EngineSimpleMap.h"
#include "chrono_models/vehicle/man/powertrain/MAN_7t_AutomaticTransmissionSimple.h"
#include "chrono_models/vehicle/man/powertrain/MAN_7t_AutomaticTransmissionSimpleMap.h"
#include "chrono_models/vehicle/man/powertrain/MAN_7t_EngineSimple.h"
#include "chrono_models/vehicle/man/powertrain/MAN_7t_EngineSimpleMap.h"
#include "chrono_models/vehicle/mrole/powertrain/mrole_AutomaticTransmissionSimpleMap.h"
#include "chrono_models/vehicle/mrole/powertrain/mrole_EngineSimple.h"
#include "chrono_models/vehicle/mrole/powertrain/mrole_EngineSimpleMap.h"
#include "chrono_models/vehicle/uaz/UAZBUS_AutomaticTransmissionSimpleMap.h"
#include "chrono_models/vehicle/uaz/UAZBUS_EngineSimpleMap.h"

using namespace chrono;
using namespace chrono::vehicle;
using modeldoc::Doc;

using namespace modelpower;

// Top engine speed [rad/s] and the C++ template read from a description.
static double max_speed(ChEngineSimpleMap& e) {
    return e.GetMaxEngineSpeed();
}
static double max_speed(ChEngineSimple& e) {
    return e.GetMaxSpeed();
}
static std::shared_ptr<ChEngine> reread(ChEngineSimpleMap&, const std::string& file) {
    return std::make_shared<EngineSimpleMap>(file);
}
static std::shared_ptr<ChEngine> reread(ChEngineSimple&, const std::string& file) {
    return std::make_shared<EngineSimple>(file);
}

int main(int, char** argv) {
    const std::string dir = argv[1];
    std::ofstream table(dir + "/models.tsv"), csv(dir + "/powertrain.csv"), trip(dir + "/roundtrip.csv");
    std::ofstream shift(dir + "/shift.csv");
    trip << std::setprecision(17);
    int variant = 0;
    std::set<std::string> written;
    auto pair = [&](const std::string& vehicle, auto engine_class, auto gearbox_class, const std::string& en,
                    const std::string& tn) {
        auto e = std::make_shared<decltype(engine_class)>("engine");
        auto t = std::make_shared<decltype(gearbox_class)>("transmission");
        e->Initialize(nullptr);
        t->Initialize(nullptr);
        Doc de = engine(vehicle, en, *e), dt = transmission(vehicle, tn, *t);
        // A class shared by two pairs has its rows once.
        for (const Doc* d : {&de, &dt})
            if (written.insert(d->name).second)
                d->tsv(table);
        const double top = max_speed(*e) * t->m_gear_ratios.back();
        std::ofstream(dir + "/engine.json") << de.json();
        std::ofstream(dir + "/transmission.json") << dt.json();
        double worst = 0;
        auto both = [&](std::ostream& out, const std::vector<Row>& rows) {
            const std::string a = run(variant, std::make_shared<decltype(engine_class)>("engine"),
                                      std::make_shared<decltype(gearbox_class)>("transmission"), rows);
            const std::string b =
                run(variant, reread(*e, dir + "/engine.json"),
                    std::make_shared<AutomaticTransmissionSimpleMap>(dir + "/transmission.json"), rows);
            out << a;
            // A gearbox with one forward gear has no shift points and no probe
            // rows; modelpower::difference reads no row of either and reports
            // a length mismatch for two empty texts.
            if (!a.empty() || !b.empty())
                worst = std::max(worst, difference(a, b));
        };
        both(csv, sweep(top));
        both(shift, probe(*t));
        trip << variant++ << ',' << vehicle << ',' << worst << '\n';
    };
    // Engine and transmission of each pair, in alphabetical order of the folder.
    pair("artcar", artcar::ARTcar_EngineSimpleMap("e"), artcar::ARTcar_AutomaticTransmissionSimpleMap("t"),
         "ARTcar_EngineSimpleMap", "ARTcar_AutomaticTransmissionSimpleMap");
    pair("bmw", bmw::BMW_E90_EngineSimpleMap("e"), bmw::BMW_E90_AutomaticTransmissionSimpleMap("t"),
         "BMW_E90_EngineSimpleMap", "BMW_E90_AutomaticTransmissionSimpleMap");
    pair("citybus", citybus::CityBus_EngineSimpleMap("e"), citybus::CityBus_AutomaticTransmissionSimpleMap("t"),
         "CityBus_EngineSimpleMap", "CityBus_AutomaticTransmissionSimpleMap");
    pair("feda", feda::FEDA_EngineSimpleMap("e"), feda::FEDA_AutomaticTransmissionSimpleMap("t"),
         "FEDA_EngineSimpleMap", "FEDA_AutomaticTransmissionSimpleMap");
    pair("gator", gator::Gator_EngineSimple("e"), gator::Gator_AutomaticTransmissionSimple("t"),
         "Gator_EngineSimple", "Gator_AutomaticTransmissionSimple");
    pair("gator", gator::Gator_EngineSimpleMap("e"), gator::Gator_AutomaticTransmissionSimpleMap("t"),
         "Gator_EngineSimpleMap", "Gator_AutomaticTransmissionSimpleMap");
    pair("gclass", gclass::G500_EngineSimpleMap("e"), gclass::G500_AutomaticTransmissionSimpleMap("t"),
         "G500_EngineSimpleMap", "G500_AutomaticTransmissionSimpleMap");
    pair("generic", generic::Generic_EngineSimpleMap("e"), generic::Generic_AutomaticTransmissionSimpleMap("t"),
         "Generic_EngineSimpleMap", "Generic_AutomaticTransmissionSimpleMap");
    pair("generic", generic::Generic_EngineSimple("e"), generic::Generic_AutomaticTransmissionSimpleMap("t"),
         "Generic_EngineSimple", "Generic_AutomaticTransmissionSimpleMap");
    pair("hmmwv", hmmwv::HMMWV_EngineSimpleMap("e"), hmmwv::HMMWV_AutomaticTransmissionSimpleMap("t"),
         "HMMWV_EngineSimpleMap", "HMMWV_AutomaticTransmissionSimpleMap");
    pair("jeep", jeep::Cherokee_EngineSimpleMap("e"), jeep::Cherokee_AutomaticTransmissionSimpleMap("t"),
         "Cherokee_EngineSimpleMap", "Cherokee_AutomaticTransmissionSimpleMap");
    pair("sedan", sedan::Sedan_EngineSimpleMap("e"), sedan::Sedan_AutomaticTransmissionSimpleMap("t"),
         "Sedan_EngineSimpleMap", "Sedan_AutomaticTransmissionSimpleMap");
    // Kraz, MTV and Unimog U401, after the pairs above.
    pair("kraz", kraz::Kraz_tractor_EngineSimpleMap("e"), kraz::Kraz_tractor_AutomaticTransmissionSimpleMap("t"),
         "Kraz_tractor_EngineSimpleMap", "Kraz_tractor_AutomaticTransmissionSimpleMap");
    pair("mtv", fmtv::FMTV_EngineSimpleMap("e"), fmtv::FMTV_AutomaticTransmissionSimpleMap("t"), "FMTV_EngineSimpleMap",
         "FMTV_AutomaticTransmissionSimpleMap");
    pair("mtv", fmtv::FMTV_EngineSimple("e"), fmtv::FMTV_AutomaticTransmissionSimple("t"), "FMTV_EngineSimple",
         "FMTV_AutomaticTransmissionSimple");
    pair("unimog", unimog::U401_EngineSimpleMap("e"), unimog::U401_AutomaticTransmissionSimpleMap("t"),
         "U401_EngineSimpleMap", "U401_AutomaticTransmissionSimpleMap");
    // Block of the HMMWV, MAN, mrole and UAZBUS pairs.
    pair("hmmwv", hmmwv::HMMWV_EngineSimple("e"), hmmwv::HMMWV_AutomaticTransmissionSimpleMap("t"),
         "HMMWV_EngineSimple", "HMMWV_AutomaticTransmissionSimpleMap");
    pair("man", man::MAN_5t_EngineSimpleMap("e"), man::MAN_5t_AutomaticTransmissionSimpleMap("t"),
         "MAN_5t_EngineSimpleMap", "MAN_5t_AutomaticTransmissionSimpleMap");
    pair("man", man::MAN_5t_EngineSimple("e"), man::MAN_5t_AutomaticTransmissionSimple("t"), "MAN_5t_EngineSimple",
         "MAN_5t_AutomaticTransmissionSimple");
    pair("man", man::MAN_7t_EngineSimpleMap("e"), man::MAN_7t_AutomaticTransmissionSimpleMap("t"),
         "MAN_7t_EngineSimpleMap", "MAN_7t_AutomaticTransmissionSimpleMap");
    pair("man", man::MAN_7t_EngineSimple("e"), man::MAN_7t_AutomaticTransmissionSimple("t"), "MAN_7t_EngineSimple",
         "MAN_7t_AutomaticTransmissionSimple");
    pair("mrole", mrole::mrole_EngineSimpleMap("e"), mrole::mrole_AutomaticTransmissionSimpleMap("t"),
         "mrole_EngineSimpleMap", "mrole_AutomaticTransmissionSimpleMap");
    pair("mrole", mrole::mrole_EngineSimple("e"), mrole::mrole_AutomaticTransmissionSimpleMap("t"),
         "mrole_EngineSimple", "mrole_AutomaticTransmissionSimpleMap");
    pair("uaz", uaz::UAZBUS_EngineSimpleMap("e"), uaz::UAZBUS_AutomaticTransmissionSimpleMap("t"),
         "UAZBUS_EngineSimpleMap", "UAZBUS_AutomaticTransmissionSimpleMap");
    // A CVT pair: the gearbox description holds the two knots of the ratio between the
    // driveshaft speeds of begin and end [rad/s], and the efficiency. Its sweep reaches the
    // engine speed of maximum power at the largest ratio, with two rows on each side of
    // both knots in forward and reverse; it has no shift points.
    auto cvt = [&](const std::string& vehicle, auto engine_class, auto gearbox_class, const std::string& en,
                   const std::string& tn) {
        auto e = std::make_shared<decltype(engine_class)>("engine");
        auto t = std::make_shared<decltype(gearbox_class)>("transmission");
        e->Initialize(nullptr);
        t->Initialize(nullptr);
        Doc de = engine(vehicle, en, *e);
        Doc dt;
        modeldoc::header(dt, vehicle, tn, "Transmission", "AutomaticTransmissionSimpleCVT");
        const std::vector<std::pair<double, double>> knots(t->m_cvt_gear_ratios.GetTable().begin(),
                                                           t->m_cvt_gear_ratios.GetTable().end());
        if (knots.size() != 4)
            throw std::runtime_error("unexpected CVT ratio table");
        dt.n("Gear Box|Driveshaft Speed Begin", knots[1].first);
        dt.n("Gear Box|Minimum Gear Ratio", knots[1].second);
        dt.n("Gear Box|Driveshaft Speed End", knots[2].first);
        dt.n("Gear Box|Maximum Gear Ratio", knots[2].second);
        dt.n("Gear Box|Efficiency", t->m_efficiency);
        for (const Doc* d : {&de, &dt})
            if (written.insert(d->name).second)
                d->tsv(table);
        std::ofstream(dir + "/engine.json") << de.json();
        std::ofstream(dir + "/transmission.json") << dt.json();
        std::vector<Row> rows = sweep(max_speed(*e) * knots[2].second);
        for (double knot : {knots[1].first, knots[2].first})
            for (double f : {1 - 1e-9, 1 + 1e-9})
                for (int mode : {0, 2})
                    rows.push_back({mode, 0.6, (mode ? -1 : 1) * knot * f});
        const std::string a = run(variant, std::make_shared<decltype(engine_class)>("engine"),
                                  std::make_shared<decltype(gearbox_class)>("transmission"), rows);
        const std::string b = run(variant, reread(*e, dir + "/engine.json"),
                                  std::make_shared<AutomaticTransmissionSimpleCVT>(dir + "/transmission.json"), rows);
        csv << a;
        trip << variant++ << ',' << vehicle << ',' << difference(a, b) << '\n';
    };
    cvt("hmmwv", hmmwv::HMMWV_EngineSimple("e"), hmmwv::HMMWV_AutomaticTransmissionSimpleCVT("t"),
        "HMMWV_EngineSimple", "HMMWV_AutomaticTransmissionSimpleCVT");
    // The shaft classes of the Duro and FMTV, after all pairs: their numbers, against the C++ templates
    // built from the descriptions. Rows of shafts.csv count from 0; roundtrip.csv goes on with the variants.
    std::ofstream shafts(dir + "/shafts.csv"), generic(dir + "/generic-powertrain.tsv");
    shafts << std::setprecision(17);
    int index = 0;
    auto shaft_row = [&](const std::string& vehicle, const std::string& name, const Doc& d, const Values& v,
                         const Values& j) {
        d.tsv(vehicle == "generic" ? generic : table);
        shafts << index++;
        for (double x : v)
            shafts << ',' << x;
        shafts << '\n';
        trip << variant++ << ',' << vehicle << ',' << name << ',' << values_difference(v, j) << '\n';
    };
    auto engine_row = [&](const std::string& vehicle, ChEngineShafts& e, const std::string& name) {
        Doc d = shafts_engine(vehicle, name, e);
        std::ofstream(dir + "/engine.json") << d.json();
        EngineShafts j(dir + "/engine.json");
        shaft_row(vehicle, name, d, engine_values(e), engine_values(j));
    };
    auto gearbox_row = [&](const std::string& vehicle, ChAutomaticTransmissionShafts& t, const std::string& name,
                           const std::vector<std::pair<double, double>>* capacity = nullptr) {
        Doc d = shafts_transmission(vehicle, name, t, capacity);
        std::ofstream(dir + "/transmission.json") << d.json();
        AutomaticTransmissionShafts j(dir + "/transmission.json");
        shaft_row(vehicle, name, d, transmission_values(t, capacity), transmission_values(j));
    };
    duro::Duro_EngineShafts de("e");
    duro::Duro_AutomaticTransmissionShafts dt("t");
    fmtv::FMTV_EngineShafts fe("e");
    fmtv::FMTV_AutomaticTransmissionShafts ft("t");
    engine_row("duro", de, "Duro_EngineShafts");
    gearbox_row("duro", dt, "Duro_AutomaticTransmissionShafts");
    engine_row("mtv", fe, "FMTV_EngineShafts");
    {
        // Row 3: the class as compiled; row 4 and the description: the map of the data file.
        shafts << index++;
        for (double x : transmission_values(ft))
            shafts << ',' << x;
        shafts << '\n';
        AutomaticTransmissionShafts data(std::string(argv[2]) + "/data/vehicle/mtv/powertrain/FMTV_AutomaticTransmissionShafts.json");
        const auto map = modelpower::table([&](auto& m) { data.SetTorqueConverterCapacityFactorMap(m); });
        gearbox_row("mtv", ft, "FMTV_AutomaticTransmissionShafts", &map);
    }
    generic::Generic_EngineShafts ge("e");
    generic::Generic_AutomaticTransmissionShafts gt("t");
    engine_row("generic", ge, "Generic_EngineShafts");
    gearbox_row("generic", gt, "Generic_AutomaticTransmissionShafts");
    {
        // Row 7: block, input shaft, motorshaft and driveshaft inertias [kg.m2], the reverse ratio, the forward
        // ratio count and ratios, and the clutch torque limit [N.m].
        auto manual_values = [](ChManualTransmissionShafts& t) {
            std::vector<double> fwd;
            double rev = 0;
            t.SetGearRatios(fwd, rev);
            Values v{t.GetTransmissionBlockInertia(), t.GetIngearShaftInertia(), t.GetMotorshaftInertia(),
                     t.GetDriveshaftInertia(), rev, double(fwd.size())};
            v.insert(v.end(), fwd.begin(), fwd.end());
            v.push_back(t.GetClutchTorqueLimit());
            return v;
        };
        generic::Generic_ManualTransmissionShafts gm("t");
        std::vector<double> fwd;
        double rev = 0;
        gm.SetGearRatios(fwd, rev);
        Doc d;
        modeldoc::header(d, "generic", "Generic_ManualTransmissionShafts", "Transmission", "ManualTransmissionShafts");
        d.n("Transmission Block Inertia", gm.GetTransmissionBlockInertia());
        d.n("Input Shaft Inertia", gm.GetIngearShaftInertia());
        d.n("Motorshaft Inertia", gm.GetMotorshaftInertia());
        d.n("Driveshaft Inertia", gm.GetDriveshaftInertia());
        d.n("Clutch Torque Limit", gm.GetClutchTorqueLimit());
        d.n("Gear Box|Reverse Gear Ratio", rev);
        d.v("Gear Box|Forward Gear Ratios", fwd);
        std::ofstream(dir + "/transmission.json") << d.json();
        ManualTransmissionShafts j(dir + "/transmission.json");
        shaft_row("generic", "Generic_ManualTransmissionShafts", d, manual_values(gm), manual_values(j));
    }
    std::remove((dir + "/engine.json").c_str());
    std::remove((dir + "/transmission.json").c_str());
    if (!table || !csv || !trip || !shift || !shafts || !generic)
        throw std::runtime_error("failed to write the outputs");
}
CPP
models="$root/src/chrono_models/vehicle"
sources=()
for class in artcar/ARTcar_{EngineSimpleMap,AutomaticTransmissionSimpleMap} \
    bmw/BMW_E90_{EngineSimpleMap,AutomaticTransmissionSimpleMap} citybus/CityBus_{EngineSimpleMap,AutomaticTransmissionSimpleMap} \
    feda/FEDA_{EngineSimpleMap,AutomaticTransmissionSimpleMap} \
    gator/Gator_{EngineSimple,EngineSimpleMap,AutomaticTransmissionSimple,AutomaticTransmissionSimpleMap} \
    gclass/G500_{EngineSimpleMap,AutomaticTransmissionSimpleMap} \
    generic/powertrain/Generic_{EngineSimple,EngineSimpleMap,AutomaticTransmissionSimpleMap} \
    generic/powertrain/Generic_{EngineShafts,AutomaticTransmissionShafts,ManualTransmissionShafts} \
    hmmwv/powertrain/HMMWV_{EngineSimpleMap,AutomaticTransmissionSimpleMap} \
    jeep/Cherokee_{EngineSimpleMap,AutomaticTransmissionSimpleMap} sedan/Sedan_{EngineSimpleMap,AutomaticTransmissionSimpleMap} \
    duro/Duro_{EngineShafts,AutomaticTransmissionShafts} kraz/Kraz_tractor_{EngineSimpleMap,AutomaticTransmissionSimpleMap} \
    mtv/powertrain/FMTV_{EngineShafts,EngineSimple,EngineSimpleMap,AutomaticTransmissionShafts} \
    mtv/powertrain/FMTV_{AutomaticTransmissionSimple,AutomaticTransmissionSimpleMap} \
    unimog/U401_{EngineSimpleMap,AutomaticTransmissionSimpleMap} \
    hmmwv/powertrain/HMMWV_{EngineSimple,AutomaticTransmissionSimpleCVT} man/powertrain/MAN_{5t,7t}_{EngineSimple,EngineSimpleMap} \
    man/powertrain/MAN_{5t,7t}_{AutomaticTransmissionSimple,AutomaticTransmissionSimpleMap} \
    mrole/powertrain/mrole_{EngineSimple,EngineSimpleMap,AutomaticTransmissionSimpleMap} \
    uaz/UAZBUS_{EngineSimpleMap,AutomaticTransmissionSimpleMap}; do
    sources+=("$models/$class.cpp")
done
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -fno-access-control \
    -DCH_API_COMPILE_MODELS -I"$here" -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" \
    -isystem "$eigen" "$tmp/reference.cpp" "${sources[@]}" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$out" "$root"
