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
#include "models-powertrain.h"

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

using namespace modelpower;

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
