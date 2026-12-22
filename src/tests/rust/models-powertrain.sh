#!/usr/bin/env bash
# Usage: bash models-powertrain.sh BUILD OUT
# Reads the EngineSimpleMap and AutomaticTransmissionSimpleMap classes of the
# HMMWV, Sedan and CityBus models (chrono_models/vehicle) and writes into OUT:
#  - models.tsv: their parameters after Initialize, as the JSON keys of the
#    templates EngineSimpleMap and AutomaticTransmissionSimpleMap (see
#    models-doc.h for the columns). Speeds are in RPM, as the templates read
#    them. This is rust/src/vehicle_models/powertrain.tsv.
#  - powertrain.csv: each engine and transmission pair in a ChPowertrainAssembly
#    on a prescribed sweep of drive mode, throttle and driveshaft speed.
#    Columns: variant (0 HMMWV, 1 Sedan, 2 CityBus), step, drive mode (0
#    forward, 1 neutral, 2 reverse), throttle, driveshaft speed [rad/s], then
#    after Synchronize: gear, gear ratio, motorshaft speed [rad/s], engine
#    torque [N.m] and driveshaft torque [N.m].
#  - shift.csv: the same columns with the engine speed 1e-9 (relative) below and
#    above each upshift point, then above and below each downshift point.
#  - roundtrip.csv: per variant, the largest difference, relative to
#    max(1, |value|), between the rows of the classes and the rows of the C++
#    JSON templates built from the exported keys.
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
#include <sstream>
#include "models-doc.h"

#include "chrono_vehicle/ChPowertrainAssembly.h"
#include "chrono_vehicle/powertrain/AutomaticTransmissionSimpleMap.h"
#include "chrono_vehicle/powertrain/EngineSimpleMap.h"
#include "chrono_models/vehicle/citybus/CityBus_AutomaticTransmissionSimpleMap.h"
#include "chrono_models/vehicle/citybus/CityBus_EngineSimpleMap.h"
#include "chrono_models/vehicle/hmmwv/powertrain/HMMWV_AutomaticTransmissionSimpleMap.h"
#include "chrono_models/vehicle/hmmwv/powertrain/HMMWV_EngineSimpleMap.h"
#include "chrono_models/vehicle/sedan/Sedan_AutomaticTransmissionSimpleMap.h"
#include "chrono_models/vehicle/sedan/Sedan_EngineSimpleMap.h"

using namespace chrono;
using namespace chrono::vehicle;
using modeldoc::Doc;

static const double rpm = CH_RPM_TO_RAD_S;

static std::vector<std::pair<double, double>> in_rpm(const ChFunctionInterp& f) {
    std::vector<std::pair<double, double>> p;
    for (auto& [x, y] : f.GetTable())
        p.push_back({x / rpm, y});
    return p;
}

static Doc engine(const std::string& vehicle, const std::string& name, ChEngineSimpleMap& e) {
    Doc d;
    modeldoc::header(d, vehicle, name, "Engine", "EngineSimpleMap");
    d.n("Maximal Engine Speed RPM", e.GetMaxEngineSpeed() / rpm);
    d.t("Map Full Throttle", in_rpm(e.m_full_throttle_map));
    d.t("Map Zero Throttle", in_rpm(e.m_zero_throttle_map));
    return d;
}

static Doc transmission(const std::string& vehicle, const std::string& name, ChAutomaticTransmissionSimpleMap& t) {
    Doc d;
    modeldoc::header(d, vehicle, name, "Transmission", "AutomaticTransmissionSimpleMap");
    const auto& g = t.m_gear_ratios;
    d.n("Gear Box|Reverse Gear Ratio", g[0]);
    d.v("Gear Box|Forward Gear Ratios", std::vector<double>(g.begin() + 1, g.end()));
    std::vector<std::pair<double, double>> shifts;
    for (auto& [down, up] : t.m_shift_points)
        shifts.push_back({down / rpm, up / rpm});
    d.t("Gear Box|Shift Points Map RPM", shifts);
    return d;
}

struct Row {
    int mode;
    double throttle, speed;
};

// Up through every gear at full throttle, coasting down, a stop, reverse,
// neutral, negative driveshaft speed and the return to forward. `top` is the
// driveshaft speed that puts the engine at its maximum speed in top gear.
static std::vector<Row> sweep(double top) {
    std::vector<Row> rows;
    auto ramp = [&](int n, int mode, double t0, double t1, double s0, double s1) {
        for (int i = 0; i < n; i++) {
            const double a = double(i) / n;
            rows.push_back({mode, t0 + (t1 - t0) * a, s0 + (s1 - s0) * a});
        }
    };
    ramp(120, 0, 1, 1, 0, 1.1 * top);
    ramp(40, 0, 1, 0, 1.1 * top, 0.6 * top);
    ramp(100, 0, 0, 0.3, 0.6 * top, 0);
    ramp(6, 0, 0.5, 0.5, 0, 0);
    ramp(20, 2, 0.8, 0.8, 0, -0.2 * top);
    ramp(10, 1, 0.4, 0.4, -0.2 * top, 0.3 * top);
    ramp(30, 0, 0.7, 0.7, 0.3 * top, 0.9 * top);
    ramp(10, 0, 0.2, 0.2, -0.1 * top, -0.1 * top);
    ramp(20, 0, 1, 0.6, 0.5 * top, 0.2 * top);
    return rows;
}

// Two rows on each side of every shift point. The gearbox compares the engine
// speed of the row before, so the second row past a point has the new gear.
static std::vector<Row> probe(const ChAutomaticTransmissionSimpleMap& t) {
    std::vector<Row> rows;
    const int gears = int(t.m_shift_points.size());
    auto hold = [&](int gear, double speed) {
        for (int i = 0; i < 2; i++)
            rows.push_back({0, 0.5, t.m_gear_ratios[gear] * speed});
    };
    for (int g = 1; g < gears; g++) {
        hold(g, t.m_shift_points[g - 1].second * (1 - 1e-9));
        hold(g, t.m_shift_points[g - 1].second * (1 + 1e-9));
    }
    for (int g = gears; g > 1; g--) {
        hold(g, t.m_shift_points[g - 1].first * (1 + 1e-9));
        hold(g, t.m_shift_points[g - 1].first * (1 - 1e-9));
    }
    return rows;
}

static std::string run(int variant,
                       std::shared_ptr<ChEngine> e,
                       std::shared_ptr<ChAutomaticTransmission> t,
                       const std::vector<Row>& rows) {
    auto p = chrono_types::make_shared<ChPowertrainAssembly>(e, t);
    p->Initialize(nullptr);
    std::ostringstream o;
    o << std::setprecision(17);
    int step = 0;
    for (const Row& r : rows) {
        t->SetDriveMode(r.mode == 0   ? ChAutomaticTransmission::DriveMode::FORWARD
                        : r.mode == 1 ? ChAutomaticTransmission::DriveMode::NEUTRAL
                                      : ChAutomaticTransmission::DriveMode::REVERSE);
        DriverInputs in{0, r.throttle, 0, 0};
        p->Synchronize(0.01 * step, in, r.speed);
        o << variant << ',' << step++ << ',' << r.mode << ',' << r.throttle << ',' << r.speed << ','
          << t->GetCurrentGear() << ',' << t->m_current_gear_ratio << ',' << t->GetOutputMotorshaftSpeed()
          << ',' << e->GetOutputMotorshaftTorque() << ',' << t->GetOutputDriveshaftTorque() << '\n';
    }
    return o.str();
}

static double difference(const std::string& a, const std::string& b) {
    std::istringstream x(a), y(b);
    double worst = 0;
    std::string p, q;
    while (std::getline(x, p, ',') && std::getline(y, q, ','))
        worst = std::max(worst, std::abs(std::stod(p) - std::stod(q)) / std::max(1.0, std::abs(std::stod(q))));
    return (x.good() || y.good()) ? 1e300 : worst;
}

int main(int, char** argv) {
    const std::string dir = argv[1];
    std::ofstream table(dir + "/models.tsv"), csv(dir + "/powertrain.csv"), trip(dir + "/roundtrip.csv");
    std::ofstream shift(dir + "/shift.csv");
    trip << std::setprecision(17);
    int variant = 0;
    auto pair = [&](const std::string& vehicle, auto engine_class, auto gearbox_class, const std::string& en,
                    const std::string& tn) {
        auto e = std::make_shared<decltype(engine_class)>("engine");
        auto t = std::make_shared<decltype(gearbox_class)>("transmission");
        e->Initialize(nullptr);
        t->Initialize(nullptr);
        Doc de = engine(vehicle, en, *e), dt = transmission(vehicle, tn, *t);
        de.tsv(table);
        dt.tsv(table);
        const double top = e->GetMaxEngineSpeed() * t->m_gear_ratios.back();
        std::ofstream(dir + "/engine.json") << de.json();
        std::ofstream(dir + "/transmission.json") << dt.json();
        double worst = 0;
        auto both = [&](std::ostream& out, const std::vector<Row>& rows) {
            const std::string a = run(variant, std::make_shared<decltype(engine_class)>("engine"),
                                      std::make_shared<decltype(gearbox_class)>("transmission"), rows);
            const std::string b =
                run(variant, std::make_shared<EngineSimpleMap>(dir + "/engine.json"),
                    std::make_shared<AutomaticTransmissionSimpleMap>(dir + "/transmission.json"), rows);
            out << a;
            worst = std::max(worst, difference(a, b));
        };
        both(csv, sweep(top));
        both(shift, probe(*t));
        trip << variant++ << ',' << vehicle << ',' << worst << '\n';
    };
    pair("hmmwv", hmmwv::HMMWV_EngineSimpleMap("e"), hmmwv::HMMWV_AutomaticTransmissionSimpleMap("t"),
         "HMMWV_EngineSimpleMap", "HMMWV_AutomaticTransmissionSimpleMap");
    pair("sedan", sedan::Sedan_EngineSimpleMap("e"), sedan::Sedan_AutomaticTransmissionSimpleMap("t"),
         "Sedan_EngineSimpleMap", "Sedan_AutomaticTransmissionSimpleMap");
    pair("citybus", citybus::CityBus_EngineSimpleMap("e"), citybus::CityBus_AutomaticTransmissionSimpleMap("t"),
         "CityBus_EngineSimpleMap", "CityBus_AutomaticTransmissionSimpleMap");
    std::remove((dir + "/engine.json").c_str());
    std::remove((dir + "/transmission.json").c_str());
    if (!table || !csv || !trip || !shift)
        throw std::runtime_error("failed to write the outputs");
}
CPP
models="$root/src/chrono_models/vehicle"
sources=()
for class in hmmwv/powertrain/HMMWV_{EngineSimpleMap,AutomaticTransmissionSimpleMap} \
    sedan/Sedan_{EngineSimpleMap,AutomaticTransmissionSimpleMap} \
    citybus/CityBus_{EngineSimpleMap,AutomaticTransmissionSimpleMap}; do
    sources+=("$models/$class.cpp")
done
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -fno-access-control \
    -DCH_API_COMPILE_MODELS -I"$here" -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" \
    -isystem "$eigen" "$tmp/reference.cpp" "${sources[@]}" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$out"
