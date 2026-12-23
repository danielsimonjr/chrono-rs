#!/usr/bin/env bash
# Usage: bash src/tests/rust/sensor-manager.sh BUILD OUT (shared Chrono_core)
# Compile the actual ChSensorManager, ChSensor, ChFilter, ChDynamicsManager and the GPS and IMU sensors without a
# ray tracing back-end, and the OptiX branch of ChSensorManager::AddSensor with the launch tests of
# ChOptixEngine::UpdateSensors on stand-in engines (the engines need CUDA). Headerless rows of OUT/cpp.csv:
#   1,manager,ordinal,filter,usage,id         MakeRngStreamId; the id is -1 to -4 for the four range errors
#   2,step,manager id,ordinal,count,(kind,stream index)...   the filter list of a sensor after each step;
#       step 7 gives the size of the sensor list, step 9 the error of an invalid graph (1), the list size and the lock
#       kinds: 0 GPS update, 1 GPS access, 2 grayscale, 3 save, 4 accelerometer update, 5 accelerometer access
#   3,fixed,base,ordinal,filter,usage,seed    GetDeterministicSeed; seed -1 no fixed seed (a clock value),
#                                             -5 no identity, -6 no stream index, -7 undeclared usage
#   4,step,manager ids...                     the ids of the managers alive after each step
#   5,call,argument,accepted value            SetMaxEngines (0) and SetRayRecursions (1) and the getters after
#   6,case,max engines,devices (n, ids...),rate,engine,engine count,device of the engine   OptiX AddSensor
#   7,case,time,sensor,launches,start set     the start test of UpdateSensors, then the launch test
#   8,step,time,launches of the dynamic sensors through ChSensorManager::Update
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
sensor=$root/src/chrono_sensor
mkdir -p "$out/chrono_sensor"
# No optional sensor back-ends.
printf '#include "chrono/ChConfig.h"\n' > "$out/chrono_sensor/ChConfigSensor.h"
# The OptiX branch of AddSensor, from its dynamic_pointer_cast to the return.
awk '/if \(auto pOptixSensor = std::dynamic_pointer_cast<ChOptixSensor>\(sensor\)\)/ { on = 1 }
     on { print } on && /^        return;$/ { getline; print; exit }' "$sensor/ChSensorManager.cpp" \
    | grep -v -e '^ *#' -e 'SetFsiSphSources' > "$out/optix_add.inc"
grep -q 'm_engines.size() < m_allowable_groups' "$out/optix_add.inc"
# The two tests of ChOptixEngine::UpdateSensors.
grep -E 'if \(m_system->GetChTime\(\) > sensor->GetNumLaunches\(\) / sensor->GetUpdateRate\(\)' \
    "$sensor/optix/ChOptixEngine.cpp" | sed 's/ *{ *$//; s/^ *//' > "$out/schedule.inc"
[ "$(wc -l < "$out/schedule.inc")" = 2 ]
start=$(sed -n 1p "$out/schedule.inc")
launch=$(sed -n 2p "$out/schedule.inc")
cat > "$out/manager.cpp" <<CPP
#include <cmath>
#include <cstdio>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>
#include "chrono/physics/ChBodyEasy.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono_sensor/ChSensorManager.h"
#include "chrono_sensor/filters/ChFilterAccess.h"
#include "chrono_sensor/filters/ChFilterGPSUpdate.h"
#include "chrono_sensor/filters/ChFilterIMUUpdate.h"
#include "chrono_sensor/sensors/ChGPSSensor.h"
#include "chrono_sensor/sensors/ChIMUSensor.h"

namespace chrono {
namespace sensor {
using std::cerr;
using std::cout;
using std::endl;
// Stand-ins of the OptiX classes: an engine keeps its sensors, records its device and applies the launch tests of
// ChOptixEngine::UpdateSensors.
struct ChOptixSensor : public ChSensor {
    ChOptixSensor(std::shared_ptr<ChBody> parent, float rate) : ChSensor(parent, rate, ChFrame<double>()) {}
};
struct ChOptixEngine {
    ChSystem* m_system;
    int device;
    std::vector<std::shared_ptr<ChOptixSensor>> m_assignedSensor;
    std::vector<bool> m_cameraStartFrames_set;
    ChOptixEngine(ChSystem* sys, unsigned int device_id, int, bool, bool) : m_system(sys), device((int)device_id) {}
    std::vector<std::shared_ptr<ChOptixSensor>> GetSensor() { return m_assignedSensor; }
    void AssignSensor(std::shared_ptr<ChOptixSensor> s) {
        m_assignedSensor.push_back(s);
        m_cameraStartFrames_set.push_back(false);
    }
    // Returns, for each sensor, whether it started and whether it launched.
    void UpdateSensors(int test, std::FILE* f) {
        for (int i = 0; i < (int)m_assignedSensor.size(); i++) {
            auto sensor = m_assignedSensor[i];
            $start {
                m_cameraStartFrames_set[i] = true;
            }
        }
        for (int i = 0; i < (int)m_assignedSensor.size(); i++) {
            auto sensor = m_assignedSensor[i];
            int launched = 0;
            $launch {
                sensor->IncrementNumLaunches();
                launched = 1;
            }
            std::fprintf(f, "7,%d,%.17g,%d,%u,%d\n", test, m_system->GetChTime(), i, sensor->GetNumLaunches(),
                         launched ? 0 : (int)m_cameraStartFrames_set[i]);
            if (launched)
                m_cameraStartFrames_set[i] = false;
        }
    }
};
struct Groups {
    ChSystem* m_system;
    bool m_verbose = false, m_debug = false;
    int m_optix_reflections = 9;
    int m_allowable_groups = 1;
    std::vector<unsigned int> m_device_list = {0};
    std::vector<std::shared_ptr<ChOptixEngine>> m_engines;
    std::vector<std::shared_ptr<ChSensor>> m_render_sensor;
    void AddSensor(std::shared_ptr<ChSensor> sensor) {
#include "optix_add.inc"
    }
};
}  // namespace sensor
}  // namespace chrono

using namespace chrono;
using namespace chrono::sensor;

static void ListRow(int step, const std::shared_ptr<ChSensor>& s) {
    std::printf("2,%d,%u,%u,%zu", step, s->GetRngManagerId(), s->GetRngSensorOrdinal(), s->GetFilterList().size());
    for (auto& f : s->GetFilterList()) {
        int kind = f->Name() == "GPS Updater" ? 0 : f->Name() == "gps access" ? 1 : f->Name() == "Grayscale" ? 2
                 : f->Name() == "save" ? 3 : f->Name() == "Accelerometer Updater" ? 4 : 5;
        // GetRngStreamIndex is protected; -fno-access-control reads it.
        std::printf(",%d,%u", kind, f->GetRngStreamIndex());
    }
    std::printf("\n");
}

static long long Code(const std::string& m) {
    if (m.find("RngUsage value out of range") != std::string::npos) return -1;
    if (m.find("stochastic filters") != std::string::npos) return -2;
    if (m.find("more sensors") != std::string::npos) return -3;
    if (m.find("more managers") != std::string::npos) return -4;
    if (m.find("no RNG identity") != std::string::npos) return -5;
    if (m.find("no RNG stream index") != std::string::npos) return -6;
    if (m.find("must name a declared purpose") != std::string::npos) return -7;
    return -100;
}

int main() {
    // 1: stream ids at each limit and one above.
    const unsigned int ids[][4] = {{0, 0, 0, 0},       {1, 2, 3, 4},          {0, 0, 0, 31},       {0, 0, 0, 32},
                                   {0, 0, 255, 1},     {0, 0, 256, 1},        {0, 1048575, 0, 1},  {0, 1048576, 0, 1},
                                   {2147483647u, 0, 0, 1}, {2147483648u, 0, 0, 1}, {2147483647u, 1048575, 255, 31},
                                   {5, 7, 9, 13},      {0xFFFFFFFFu, 0, 0, 1}, {0, 0, 0xFFFFFFFFu, 1}, {3, 0, 0, 14}};
    for (auto& k : ids) {
        long long code = 0;
        unsigned long long id = 0;
        try {
            id = ChSensorManager::MakeRngStreamId(k[0], k[1], k[2], (RngUsage)k[3]);
        } catch (std::exception& e) {
            code = Code(e.what());
        }
        if (code)
            std::printf("1,%u,%u,%u,%u,%lld\n", k[0], k[1], k[2], k[3], code);
        else
            std::printf("1,%u,%u,%u,%u,%llu\n", k[0], k[1], k[2], k[3], id);
    }

    ChSystemNSC sys;
    auto body = chrono_types::make_shared<ChBodyEasySphere>(0.5, 1000, true, false);
    sys.AddBody(body);
    auto noise = chrono_types::make_shared<ChNoiseNone>();
    auto manager = std::make_unique<ChSensorManager>(&sys);
    // 2: filter lists. Pushes before and after the sensor joins the manager.
    auto gps = chrono_types::make_shared<ChGPSSensor>(body, 10.f, ChFrame<double>(), ChVector3d(-89.4, 43.07, 260), noise);
    ListRow(0, gps);
    gps->PushFilter(chrono_types::make_shared<ChFilterGPSAccess>("gps access"));
    ListRow(1, gps);
    auto acc = chrono_types::make_shared<ChAccelerometerSensor>(body, 20.f, ChFrame<double>(), noise);
    acc->PushFilter(chrono_types::make_shared<ChFilterAccelAccess>("acc access"));
    acc->PushFilter(chrono_types::make_shared<ChFilterAccelAccess>("acc access"));
    ListRow(2, acc);
    manager->AddSensor(gps);
    ListRow(3, gps);
    manager->AddSensor(acc);
    ListRow(4, acc);
    acc->PushFilter(chrono_types::make_shared<ChFilterAccelAccess>("acc access"));
    ListRow(5, acc);
    manager->AddSensor(gps);  // a duplicate takes no ordinal
    auto acc2 = chrono_types::make_shared<ChAccelerometerSensor>(body, 20.f, ChFrame<double>(), noise);
    manager->AddSensor(acc2);
    ListRow(6, acc2);
    std::printf("2,7,%zu,0,0\n", manager->GetSensorList().size());
    // An access filter in front of the update filter has no input buffer: AddSensor throws after the sensor
    // joined the list, with its ordinal and its stream indices, and before its list is locked.
    auto bad = chrono_types::make_shared<ChAccelerometerSensor>(body, 20.f, ChFrame<double>(), noise);
    bad->PushFilterFront(chrono_types::make_shared<ChFilterAccelAccess>("acc access"));
    ListRow(8, bad);
    try {
        manager->AddSensor(bad);
    } catch (std::exception& e) {
        std::printf("2,9,%d,%zu,%d\n", std::string(e.what()).find("cannot be supplied a null input buffer") != std::string::npos,
                    manager->GetSensorList().size(), (int)bad->m_filter_list_locked);
    }
    ListRow(10, bad);

    // 3: seeds of registered and unregistered sensors.
    auto loose = chrono_types::make_shared<ChAccelerometerSensor>(body, 20.f, ChFrame<double>(), noise);
    struct SeedCase { std::shared_ptr<ChSensor> s; unsigned int filter; unsigned int usage; };
    std::vector<SeedCase> cases = {{gps, 0, 1}, {gps, 1, 3}, {acc, 2, 13}, {acc2, 0, 4}, {loose, 0, 1}, {bad, 1, 1},
                                   {gps, 0xFFFFFFFFu, 1}, {gps, 0, 0}, {gps, 0, 14}, {gps, 300, 1}};
    for (int fixed = 0; fixed < 3; fixed++) {
        unsigned int base = fixed == 1 ? 12345u : 0xFFFFFFFFu;
        if (fixed)
            ChSensorManager::SetRandomSeed(base);
        else
            ChSensorManager::ClearRandomSeed();
        for (auto& c : cases) {
            long long code = 0;
            unsigned long long seed = 0;
            try {
                seed = ChSensorManager::GetDeterministicSeed(c.s, (RngUsage)c.usage, c.filter);
                if (!fixed) code = -1;
            } catch (std::exception& e) {
                code = Code(e.what());
            }
            std::printf("3,%d,%u,%u,%u,%u,", fixed ? (int)ChSensorManager::HasRandomSeed() : 0, fixed ? base : 0,
                        c.s->GetRngSensorOrdinal(), c.filter, c.usage);
            if (code) std::printf("%lld\n", code); else std::printf("%llu\n", seed);
        }
    }
    ChSensorManager::ClearRandomSeed();
    std::printf("3,%d,0,0,0,0,0\n", (int)ChSensorManager::HasRandomSeed());

    // 4: manager ids are the lowest free slots.
    {
        auto a = std::make_unique<ChSensorManager>(&sys);
        auto b = std::make_unique<ChSensorManager>(&sys);
        std::printf("4,0,%u,%u,%u\n", manager->m_rng_manager_id, a->m_rng_manager_id, b->m_rng_manager_id);
        a.reset();
        auto c = std::make_unique<ChSensorManager>(&sys);
        std::printf("4,1,%u,%u,%u\n", manager->m_rng_manager_id, b->m_rng_manager_id, c->m_rng_manager_id);
        manager.reset();
        b.reset();
        auto d = std::make_unique<ChSensorManager>(&sys);
        std::printf("4,2,%u,%u\n", c->m_rng_manager_id, d->m_rng_manager_id);
    }

    // 5: setters and defaults.
    {
        ChSensorManager m(&sys);
        std::printf("5,2,0,%d\n5,3,0,%d\n5,4,0,%d\n5,5,0,%zu\n", m.GetMaxEngines(), m.GetRayRecursions(),
                    (int)m.GetVerbose(), m.GetDeviceList().size());
        for (int v : {5, 0, -3, 999, 1000, 1, 2147483647}) {
            m.SetMaxEngines(v);
            std::printf("5,0,%d,%d\n", v, m.GetMaxEngines());
        }
        for (int v : {4, -1, 0, -2147483647, 100}) {
            m.SetRayRecursions(v);
            std::printf("5,1,%d,%d\n", v, m.GetRayRecursions());
        }
        m.SetVerbose(true);
        std::printf("5,4,1,%d\n", (int)m.GetVerbose());
    }

    // 6 and 7: the OptiX branch of AddSensor and the launch tests on the stand-in engines.
    struct GroupCase { int max; std::vector<unsigned int> devices; std::vector<float> rates; };
    std::vector<GroupCase> groups = {{1, {0}, {10, 20, 10.0005f, 30}},
                                     {3, {4, 5, 6}, {10, 20, 10.0005f, 30, 20.002f, 10.5f}},
                                     {2, {7, 8}, {10, 10.001f, 10.0009f, 9.9991f}},
                                     {2, {7, 8}, {5, 6, 7}}};
    for (int g = 0; g < (int)groups.size(); g++) {
        Groups m{&sys};
        m.m_allowable_groups = groups[g].max;
        m.m_device_list = groups[g].devices;
        std::vector<std::shared_ptr<ChOptixSensor>> sensors;
        for (float r : groups[g].rates) {
            auto s = chrono_types::make_shared<ChOptixSensor>(body, r);
            if (g == 3)
                s->SetCollectionWindow(0.05f);
            m.AddSensor(s);
            sensors.push_back(s);
            int engine = -1;
            for (int e = 0; e < (int)m.m_engines.size(); e++)
                for (auto& x : m.m_engines[e]->m_assignedSensor)
                    if (x == s) engine = e;
            std::printf("6,%d,%d,%zu", g, groups[g].max, groups[g].devices.size());
            for (auto d : groups[g].devices) std::printf(",%u", d);
            std::printf(",%.9g,%d,%zu,%d\n", r, engine, m.m_engines.size(), m.m_engines[engine]->device);
        }
        if (g == 3) {
            for (int k = 0; k <= 40; k++) {
                sys.SetChTime(k * 0.0125);
                for (auto& e : m.m_engines)
                    e->UpdateSensors(k, stdout);
            }
        }
    }

    // 8: the dynamic sensors through ChSensorManager::Update.
    {
        sys.SetChTime(0);
        ChSensorManager m(&sys);
        auto a = chrono_types::make_shared<ChAccelerometerSensor>(body, 30.f, ChFrame<double>(), noise);
        a->PushFilter(chrono_types::make_shared<ChFilterAccelAccess>());
        a->SetCollectionWindow(0.01f);
        m.AddSensor(a);
        for (int k = 1; k <= 20; k++) {
            sys.DoStepDynamics(0.005);
            m.Update();
            std::printf("8,%d,%.17g,%u\n", k, sys.GetChTime(), a->GetNumLaunches());
        }
    }
    return 0;
}
CPP
srcs=()
for f in sensors/ChSensor sensors/ChNoiseModel sensors/ChGPSSensor sensors/ChIMUSensor filters/ChFilter \
    filters/ChFilterAccess filters/ChFilterGPSUpdate filters/ChFilterIMUUpdate utils/ChGPSUtils ChDynamicsManager \
    ChSensorManager; do
    srcs+=("$sensor/$f.cpp")
done
"${CXX:-$compiler}" -std=c++17 -O2 -g0 -DNDEBUG -DChApiEXPORT= -DChApiIMPORT= -fno-access-control \
    -I"$out" -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" \
    "$out/manager.cpp" "${srcs[@]}" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/manager"
"$out/manager" > "$out/cpp.csv" 2> "$out/warnings.txt"
