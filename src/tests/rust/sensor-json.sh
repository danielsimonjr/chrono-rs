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

# The camera, lidar and radar readers and CreateFilterJSON need a ray tracing back-end: their bodies are
# extracted from ChSensorUtilsJSON.cpp and compiled against classes that record the constructor arguments.
# Rows:
#   2, file, template (0 camera, 1 lidar, 2 radar), lag, collection window (-1 when not set), arguments...
#     camera: rate, width, height, hfov, supersample factor, lens model
#     lidar:  rate, width, height, hfov, max v angle, min v angle, max distance, beam shape, sample radius,
#             vertical divergence, horizontal divergence, return mode, near clip
#     radar:  rate, width, height, hfov, vfov, max distance, near clip
#   3, file, filter index, filter type (index in the list of filters below), arguments..., has name
#   4, case, outcome (0 read, 1 std::invalid_argument)
cp "$root"/data/sensor/json/generic/{Camera,Lidar}.json "$out/json/"
cp "$root"/data/sensor/json/Velodyne/{HDL-32E,VLP-16}.json "$out/json/"
cat > "$out/json/CameraFov.json" <<'JSON'
{"Type": "Sensor", "Template": "Camera",
 "Properties": {"Update Rate": 12.5, "Width": 64, "Height": 48, "Horizontal Field of View": 2.1, "Lens Model": "FOV_LENS"}}
JSON
cat > "$out/json/CameraTyped.json" <<'JSON'
{"Type": "Sensor", "Template": "Camera",
 "Properties": {"Update Rate": 7, "Width": 3, "Height": 2, "Horizontal Field of View": 0.7, "Supersample Factor": 3,
  "Lens Type": "", "Lens Model": "FOV_LENS", "Lag": 0.125, "Exposure Time": 0.01}}
JSON
cat > "$out/json/LidarModes.json" <<'JSON'
{"Type": "Sensor", "Template": "Lidar",
 "Properties": {"Update Rate": 10, "Width": 20, "Height": 4, "Horizontal Field of View": 1.5,
  "Max Vertical Angle": 0.3, "Min Vertical Angle": -0.1, "Max Distance": 40.5, "Sample Radius": 3,
  "Vertical Divergence Angle": 0.002, "Horizontal Divergence Angle": 0.004, "Return Mode": "MEAN_RETURN",
  "Near Clip": 0.25, "Lag": 0.05, "Collection Window": 0.1},
 "Filters": [{"Filter": "ChFilterDIAccess"}, {"Filter": "ChFilterLidarIntensityClip", "Intensity Threshold": 0.1,
   "Default Distance": 0}, {"Filter": "ChFilterLidarReduce", "Reduce Radius": 2},
  {"Filter": "ChFilterLidarReduce", "Return Mode": "DUAL_RETURN", "Reduce Radius": 1, "Name": "Dual"},
  {"Filter": "ChFilterSavePtCloud", "Data Path": "out/"}, {"Filter": "ChFilterXYZIAccess"}]}
JSON
for mode in FIRST_RETURN LAST_RETURN DUAL_RETURN; do
    sed "s/MEAN_RETURN/$mode/" "$out/json/LidarModes.json" > "$out/json/Lidar$mode.json"
done
cat > "$out/json/Radar.json" <<'JSON'
{"Type": "Sensor", "Template": "Radar",
 "Properties": {"Update Rate": 25, "Width": 30, "Height": 10, "Horizontal Field of View": 0.8,
  "Vertical Field of View": 0.15, "Max Distance": 120, "Near Clip": 0.5, "Lag": 0.3, "Collection Window": 0.02},
 "Filters": [{"Filter": "ChFilterRadarProcess"}, {"Filter": "ChFilterRadarXYZReturn", "Name": "xyz"},
  {"Filter": "ChFilterRadarSavePC", "Data Path": "radar/"}, {"Filter": "ChFilterRadarAccess"},
  {"Filter": "ChFilterRadarXYZAccess"}]}
JSON
cat > "$out/json/Filters.json" <<'JSON'
{"Filters": [{"Filter": "ChFilterCameraNoiseConstNormal", "Mean": 0.1, "Standard Deviation": 0.2, "Name": "n"},
  {"Filter": "ChFilterSave", "Data Path": "img/"}, {"Filter": "ChFilterSave"}, {"Filter": "ChFilterImageResize",
   "Width": 320, "Height": 240}, {"Filter": "ChFilterAccelAccess"}, {"Filter": "ChFilterGyroAccess"},
  {"Filter": "ChFilterMagnetAccess"}, {"Filter": "ChFilterGPSAccess", "Name": "g"}]}
JSON
cat > "$out/json/Unknown.json" <<'JSON'
{"Filters": [{"Filter": "ChFilterGrayscale"}, {"Filter": "ChFilterTachometerAccess"}]}
JSON
cat > "$out/optical.cpp" <<'CPP'
#include <cstdio>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>
#include "chrono/physics/ChBody.h"
#include "chrono/input_output/ChUtilsJSON.h"
#include "chrono_thirdparty/rapidjson/document.h"
#define CHRONO_HAS_OPTIX
namespace optical {
using namespace chrono;
using namespace rapidjson;
enum class CameraLensModelType { PINHOLE, FOV_LENS, RADIAL };
enum class LidarBeamShape { RECTANGULAR, ELLIPTICAL };
enum class LidarReturnMode { STRONGEST_RETURN, MEAN_RETURN, FIRST_RETURN, LAST_RETURN, DUAL_RETURN };
const char* kFilters[] = {"ChFilterCameraNoiseConstNormal", "ChFilterCameraNoisePixDep", "ChFilterLidarNoiseXYZI",
    "ChFilterVisualize", "ChFilterSave", "ChFilterSavePtCloud", "ChFilterGrayscale", "ChFilterR8Access",
    "ChFilterRGBA8Access", "ChFilterXYZIAccess", "ChFilterDIAccess", "ChFilterAccelAccess", "ChFilterGyroAccess",
    "ChFilterMagnetAccess", "ChFilterGPSAccess", "ChFilterPCfromDepth", "ChFilterLidarIntensityClip",
    "ChFilterLidarReduce", "ChFilterRadarXYZReturn", "ChFilterRadarProcess", "ChFilterRadarSavePC",
    "ChFilterRadarAccess", "ChFilterRadarXYZAccess", "ChFilterVisualizePointCloud", "ChFilterImageResize"};
struct ChFilter {
    int type = -1;
    std::vector<double> v;
    bool named = false;
    void add() {}
    template <class T, class... R>
    void add(T t, R... r) { put(t); add(r...); }
    void put(const std::string& s) { named = named || !s.empty(); }
    void put(LidarReturnMode m) { v.push_back(double(int(m))); }
    template <class T>
    void put(T x) { v.push_back(double(x)); }
};
#define FILTER(N, I) struct N : ChFilter { template <class... A> N(A... a) { type = I; add(a...); } };
FILTER(ChFilterCameraNoiseConstNormal, 0) FILTER(ChFilterCameraNoisePixDep, 1) FILTER(ChFilterLidarNoiseXYZI, 2)
FILTER(ChFilterVisualize, 3) FILTER(ChFilterSave, 4) FILTER(ChFilterSavePtCloud, 5) FILTER(ChFilterGrayscale, 6)
FILTER(ChFilterR8Access, 7) FILTER(ChFilterRGBA8Access, 8) FILTER(ChFilterXYZIAccess, 9) FILTER(ChFilterDIAccess, 10)
FILTER(ChFilterAccelAccess, 11) FILTER(ChFilterGyroAccess, 12) FILTER(ChFilterMagnetAccess, 13)
FILTER(ChFilterGPSAccess, 14) FILTER(ChFilterPCfromDepth, 15) FILTER(ChFilterLidarIntensityClip, 16)
FILTER(ChFilterLidarReduce, 17) FILTER(ChFilterRadarXYZReturn, 18) FILTER(ChFilterRadarProcess, 19)
FILTER(ChFilterRadarSavePC, 20) FILTER(ChFilterRadarAccess, 21) FILTER(ChFilterRadarXYZAccess, 22)
FILTER(ChFilterVisualizePointCloud, 23) FILTER(ChFilterImageResize, 24)
struct ChSensor {
    int kind = -1;
    std::vector<double> v;
    double lag = -1, window = -1;
    std::vector<std::shared_ptr<ChFilter>> filters;
    void SetLag(float x) { lag = x; }
    void SetCollectionWindow(float x) { window = x; }
    void PushFilter(std::shared_ptr<ChFilter> f) { filters.push_back(f); }
};
struct ChCameraSensor : ChSensor {
    ChCameraSensor(std::shared_ptr<ChBody>, float rate, ChFrame<double>, unsigned w, unsigned h, float fov, unsigned ss,
                   CameraLensModelType lens) {
        kind = 0, v = {rate, double(w), double(h), fov, double(ss), double(int(lens))};
    }
};
struct ChLidarSensor : ChSensor {
    ChLidarSensor(std::shared_ptr<ChBody>, float rate, ChFrame<double>, unsigned w, unsigned h, float hfov, float maxv,
                  float minv, float maxd, LidarBeamShape shape, unsigned radius, float vdiv, float hdiv,
                  LidarReturnMode mode, float near) {
        kind = 1, v = {rate, double(w), double(h), hfov, maxv, minv, maxd, double(int(shape)), double(radius), vdiv,
                       hdiv, double(int(mode)), near};
    }
};
struct ChRadarSensor : ChSensor {
    ChRadarSensor(std::shared_ptr<ChBody>, float rate, ChFrame<double>, unsigned w, unsigned h, float hfov, float vfov,
                  float maxd, float near) {
        kind = 2, v = {rate, double(w), double(h), hfov, vfov, maxd, near};
    }
};
std::shared_ptr<ChFilter> CreateFilterJSON(const Value& value);
std::string GetStringMemberWithDefault(const Value& value, const char* member, const char* def = "");
#include "readers.inc"
}  // namespace optical
using namespace optical;
void Print(int file, std::shared_ptr<ChSensor> s) {
    std::printf("2,%d,%d,%.17g,%.17g", file, s->kind, s->lag, s->window);
    for (double x : s->v) std::printf(",%.17g", x);
    std::printf("\n");
}
void Filters(int file, std::shared_ptr<ChSensor> s) {
    for (size_t i = 0; i < s->filters.size(); i++) {
        auto& f = *s->filters[i];
        std::printf("3,%d,%zu,%d", file, i, f.type);
        for (double x : f.v) std::printf(",%.17g", x);
        std::printf(",%d\n", int(f.named));
    }
}
template <class F>
void Outcome(int id, F read) {
    int code = 0;
    try { read(); } catch (const std::invalid_argument&) { code = 1; }
    std::printf("4,%d,%d\n", id, code);
}
int main(int argc, char** argv) {
    const std::string dir = std::string(argv[1]) + "/";
    auto body = chrono_types::make_shared<ChBody>();
    ChFrame<double> pose;
    const char* cameras[] = {"Camera", "CameraFov", "CameraTyped"};
    const char* lidars[] = {"Lidar", "HDL-32E", "VLP-16", "LidarModes", "LidarFIRST_RETURN", "LidarLAST_RETURN",
                            "LidarDUAL_RETURN"};
    int file = 0;
    for (auto name : cameras) {
        std::shared_ptr<ChSensor> s = ReadCameraSensorJSON(dir + name + ".json", body, pose);
        ReadFilterListJSON(dir + name + ".json", s);
        Print(file, s), Filters(file++, s);
    }
    for (auto name : lidars) {
        std::shared_ptr<ChSensor> s = ReadLidarSensorJSON(dir + name + ".json", body, pose);
        ReadFilterListJSON(dir + name + ".json", s);
        Print(file, s), Filters(file++, s);
    }
    std::shared_ptr<ChSensor> radar = ReadRadarSensorJSON(dir + "Radar.json", body, pose);
    ReadFilterListJSON(dir + "Radar.json", radar);
    Print(file, radar), Filters(file++, radar);
    auto list = std::make_shared<ChSensor>();
    ReadFilterListJSON(dir + "Filters.json", list);
    Filters(file++, list);
    // Typed readers reject other templates; an unknown filter throws after the filters before it.
    Outcome(0, [&] { ReadCameraSensorJSON(dir + "Lidar.json", body, pose); });
    Outcome(1, [&] { ReadLidarSensorJSON(dir + "Radar.json", body, pose); });
    Outcome(2, [&] { ReadRadarSensorJSON(dir + "Camera.json", body, pose); });
    auto partial = std::make_shared<ChSensor>();
    Outcome(3, [&] { ReadFilterListJSON(dir + "Unknown.json", partial); });
    std::printf("4,4,%zu\n", partial->filters.size());
}
CPP
utils=$root/src/chrono_sensor/utils/ChSensorUtilsJSON.cpp
for f in 'std::shared_ptr<ChCameraSensor> ReadCameraSensorJSON' 'std::shared_ptr<ChLidarSensor> ReadLidarSensorJSON' \
    'std::shared_ptr<ChRadarSensor> ReadRadarSensorJSON' 'void ReadFilterListJSON' 'std::shared_ptr<ChFilter> CreateFilterJSON' \
    'std::string GetStringMemberWithDefault'; do
    sed -n "/^$f(/,/^}/p" "$utils" | grep . || { echo "Missing $f" >&2; exit 1; }
done > "$out/readers.inc"
"${CXX:-$compiler}" -std=c++17 -O2 -g0 -DNDEBUG -DChApiEXPORT= -DChApiIMPORT= \
    -I"$out" -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" \
    "$out/optical.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/optical"
"$out/optical" "$out/json" >> "$out/cpp.csv"
