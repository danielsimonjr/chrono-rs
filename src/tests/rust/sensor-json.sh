#!/usr/bin/env bash
# Usage: bash src/tests/rust/sensor-json.sh BUILD OUT (shared Chrono_core)
# Compile the actual ChSensorUtilsJSON readers for the dynamic sensors without
# a ray tracing back-end. Read the generic GPS, accelerometer, gyroscope and
# magnetometer files of data/sensor/json and the files written below, at
# simulation time 0.37 s. Private parameters are read with -fno-access-control.
# Headerless cpp.csv rows:
#   0, file, kind, update rate, lag, collection window, launch count,
#      reference xyz, noise type (0 none, 1 normal, 2 drift, -1 absent),
#      noise update rate, mean xyz, standard deviation xyz, drift bias, tau
#   1, case, outcome (0 success, 1 invalid_argument, 2 other exception)
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
sensor=$root/src/chrono_sensor
mkdir -p "$out/chrono_sensor" "$out/json"
printf '#include "chrono/ChConfig.h"\n' > "$out/chrono_sensor/ChConfigSensor.h"
cp "$root"/data/sensor/json/generic/{GPS,Accelerometer,Gyroscope,Magnetometer}.json "$out/json/"
cat > "$out/json/Windowed.json" <<'JSON'
{"Type": "Sensor", "Template": "GPS",
 "Properties": {"Update Rate": 33.3, "Lag": -0.5, "Collection Window": 0.01,
  "GPS Reference": [179.95, -12.25, 1.5], "Noise Model": {"Noise Type": "ChNoiseNone"}}}
JSON
cat > "$out/json/Drifting.json" <<'JSON'
{"Type": "Sensor", "Template": "Accelerometer",
 "Properties": {"Update Rate": 77.7, "Collection Window": 0.5,
  "Noise Model": {"Noise Type": "ChNoiseNormalDrift", "Update Rate": 77.7, "Mean": [0.1, 0.2, 0.3],
   "Standard Deviation": [0.01, 0.02, 0.03], "Bias Drift": 0.01, "Tau Drift": 0.3}}}
JSON
cat > "$out/json/Walk.json" <<'JSON'
{"Type": "Sensor", "Template": "GPS",
 "Properties": {"Update Rate": 10, "GPS Reference": [0, 0, 0],
  "Noise Model": {"Noise Type": "ChNoiseRandomWalks", "Mean": 0, "Sigma": 1}}}
JSON
cat > "$out/json/Camera.json" <<'JSON'
{"Type": "Sensor", "Template": "Camera", "Properties": {"Update Rate": 30}}
JSON
cat > "$out/reader.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include "chrono/physics/ChSystemNSC.h"
#include "chrono_sensor/utils/ChSensorUtilsJSON.h"
#include "chrono_sensor/filters/ChFilterGPSUpdate.h"
#include "chrono_sensor/filters/ChFilterIMUUpdate.h"
#include "chrono_sensor/sensors/ChNoiseModel.h"

using namespace chrono;
using namespace chrono::sensor;

void Write(const ChVector3d& v) {
    std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
}

std::shared_ptr<ChNoiseModel> Noise(std::shared_ptr<ChSensor> s) {
    auto f = s->GetFilterList().front();
    if (auto g = std::dynamic_pointer_cast<ChFilterGPSUpdate>(f)) return g->m_noise_model;
    if (auto a = std::dynamic_pointer_cast<ChFilterAccelerometerUpdate>(f)) return a->m_noise_model;
    if (auto g = std::dynamic_pointer_cast<ChFilterGyroscopeUpdate>(f)) return g->m_noise_model;
    if (auto m = std::dynamic_pointer_cast<ChFilterMagnetometerUpdate>(f)) return m->m_noise_model;
    return nullptr;
}

void Print(int file, std::shared_ptr<ChSensor> s) {
    int kind = -1;
    ChVector3d reference;
    if (auto g = std::dynamic_pointer_cast<ChGPSSensor>(s)) kind = 0, reference = g->GetGPSReference();
    if (std::dynamic_pointer_cast<ChAccelerometerSensor>(s)) kind = 1;
    if (std::dynamic_pointer_cast<ChGyroscopeSensor>(s)) kind = 2;
    if (auto m = std::dynamic_pointer_cast<ChMagnetometerSensor>(s)) kind = 3, reference = m->GetGPSReference();
    std::cout << 0 << ',' << file << ',' << kind << ',' << s->GetUpdateRate() << ',' << s->GetLag() << ','
              << s->GetCollectionWindow() << ',' << s->GetNumLaunches();
    Write(reference);
    auto noise = Noise(s);
    int type = -1;
    double rate = 0, bias = 0, tau = 0;
    ChVector3d mean, stdev;
    if (std::dynamic_pointer_cast<ChNoiseNone>(noise)) type = 0;
    if (auto n = std::dynamic_pointer_cast<ChNoiseNormal>(noise)) type = 1, mean = n->m_mean, stdev = n->m_stdev;
    if (auto n = std::dynamic_pointer_cast<ChNoiseNormalDrift>(noise)) {
        type = 2, rate = n->m_updateRate, mean = n->m_mean, stdev = n->m_stdev;
        bias = n->m_drift_bias, tau = n->m_tau_drift;
    }
    std::cout << ',' << type << ',' << rate;
    Write(mean);
    Write(stdev);
    std::cout << ',' << bias << ',' << tau << '\n';
}

template <class F>
void Outcome(int id, F read) {
    int code = 0;
    try {
        read();
    } catch (const std::invalid_argument&) {
        code = 1;
    } catch (...) {
        code = 2;
    }
    std::cout << 1 << ',' << id << ',' << code << '\n';
}

int main(int argc, char** argv) {
    std::cout << std::setprecision(17);
    const std::string dir = argv[1];
    ChSystemNSC sys;
    auto body = chrono_types::make_shared<ChBody>();
    sys.AddBody(body);
    sys.SetChTime(0.37);
    ChFrame<double> pose({0.1, 0.2, 0.3}, QUNIT);
    const char* files[] = {"GPS", "Accelerometer", "Gyroscope", "Magnetometer", "Windowed", "Drifting"};
    for (int i = 0; i < 6; i++)
        Print(i, ReadSensorJSON(dir + "/" + files[i] + ".json", body, pose));
    // Typed readers reject other templates; unsupported noise, templates and filters.
    Outcome(0, [&] { ReadGPSSensorJSON(dir + "/Accelerometer.json", body, pose); });
    Outcome(1, [&] { ReadSensorJSON(dir + "/Walk.json", body, pose); });
    Outcome(2, [&] { ReadSensorJSON(dir + "/Camera.json", body, pose); });
    // Access filters of the dynamic sensors need a ray tracing back-end in CreateFilterJSON.
    Outcome(3, [&] { ReadFilterListJSON(dir + "/GPS.json", ReadSensorJSON(dir + "/GPS.json", body, pose)); });
    Outcome(4, [&] { ReadMagnetometerSensorJSON(dir + "/Magnetometer.json", body, pose); });
}
CPP
"${CXX:-$compiler}" -std=c++17 -O2 -g0 -DNDEBUG -DChApiEXPORT= -DChApiIMPORT= -fno-access-control \
    -I"$out" -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" \
    "$out/reader.cpp" "$sensor/utils/ChSensorUtilsJSON.cpp" "$sensor/sensors/ChSensor.cpp" \
    "$sensor/sensors/ChNoiseModel.cpp" "$sensor/sensors/ChGPSSensor.cpp" "$sensor/sensors/ChIMUSensor.cpp" \
    "$sensor/filters/ChFilter.cpp" "$sensor/filters/ChFilterAccess.cpp" "$sensor/filters/ChFilterGPSUpdate.cpp" \
    "$sensor/filters/ChFilterIMUUpdate.cpp" "$sensor/utils/ChGPSUtils.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/reader"
"$out/reader" "$out/json" > "$out/cpp.csv"
