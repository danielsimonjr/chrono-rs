#!/usr/bin/env bash
# Usage: bash src/tests/rust/radar-process.sh BUILD OUT (shared Chrono_core)
# Compile the actual ChFilterRadarProcess, Dbscan.cpp and Kdtree.cpp without a
# ray tracing back-end and call Apply() on six radar buffers. The input buffer
# is set directly, which -fno-access-control allows. Scans 0 and 1 are listed
# in rows 3; scans 2 to 5 follow the formula of input() below, which uses only
# exact or correctly rounded float operations. vel_z carries the source index,
# because Apply() overwrites objectId with the cluster number.
# Headerless cpp.csv rows:
#   0, scan, Beam_return_count, invalid_returns, Num_clusters
#   1, scan, slot, source index, x, y, z, vel_x, vel_y, objectId, amplitude
#   2, scan, cluster, centroid xyz, avg_velocity xyz, amplitude
#   3, scan, index, range, azimuth, elevation, doppler xyz, amplitude, objectId
#   4, case, epsilon, minimum points, return code of DBSCAN::Run, cluster count
#   5, case, cluster, member order, point index
#   6, length, checksum, first items of std::shuffle of 0..length-1 with a
#      fresh std::default_random_engine, as the sampling of the bins calls it.
#      The checksum is the sum of (k + 1) * item k modulo 2^32. Lengths up to
#      46340 take the path of libstdc++ that draws two positions at once.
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
printf '#include "chrono/ChConfig.h"\n' > "$out/chrono_sensor/ChConfigSensor.h"
# Without a back-end, ChSensorBuffer.h declares the CPU radar buffers only in
# its Vulkan and Metal branch. Read that branch once, then hide the macro again.
printf '#define CHRONO_HAS_VULKAN_RT\n#include "chrono_sensor/sensors/ChSensorBuffer.h"\n#undef CHRONO_HAS_VULKAN_RT\n' > "$out/prelude.h"
cat > "$out/process.cpp" <<'CPP'
#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <numeric>
#include <random>
#include <vector>
#include "chrono_sensor/filters/ChFilterRadarProcess.h"
#include "chrono_sensor/utils/Dbscan.h"
using namespace chrono::sensor;

static void Print(float v) { std::printf(",%.17g", (double)v); }

// Exact or correctly rounded float operations only, so Rust repeats them.
static RadarReturn Input(int scan, int i) {
    RadarReturn r{};
    int body = 0;
    float step = 0.125f;
    if (scan == 2) { body = i % 4; step = 1.f; }
    if (scan == 4) body = i % 2 == 0 ? 1 : 3;
    r.range = 2.f + float(i % 50) * step + 20.f * float(body);
    r.azimuth = float((i * 7919LL) % 601 - 300) * 0.001f;
    r.elevation = float((i * 104729LL) % 201 - 100) * 0.002f;
    r.doppler_velocity[0] = float(i % 13) * 0.5f - 3.f;
    r.doppler_velocity[1] = float(i % 7) - 3.f;
    r.doppler_velocity[2] = float(i);
    r.amplitude = (scan == 2 && i % 11 == 0) ? 0.f : float(1 + i % 5) * 0.25f;
    r.objectId = scan == 2 ? float(body) - 1.f + 0.5f : float(body);
    return r;
}

static void Run(int scan, std::vector<RadarReturn> in) {
    ChFilterRadarProcess filter;
    auto buffer = std::make_shared<SensorDeviceRadarBuffer>();
    buffer->Width = (unsigned int)in.size();
    buffer->Height = 1;
    buffer->Buffer = std::shared_ptr<RadarReturn[]>(new RadarReturn[in.size()]);
    for (size_t i = 0; i < in.size(); i++)
        buffer->Buffer[i] = in[i];
    auto output = std::make_shared<SensorDeviceRadarXYZBuffer>();
    output->Width = buffer->Width;
    output->Height = 1;
    output->Buffer = std::shared_ptr<RadarXYZReturn[]>(new RadarXYZReturn[in.size()]);
    filter.m_buffer_in = buffer;
    filter.m_buffer_out = output;
    filter.Apply();
    std::printf("0,%d,%d,%d,%d\n", scan, output->Beam_return_count, output->invalid_returns, output->Num_clusters);
    for (int k = 0; k < output->Beam_return_count; k++) {
        const RadarXYZReturn& p = output->Buffer[k];
        std::printf("1,%d,%d,%d", scan, k, (int)p.vel_z);
        Print(p.x); Print(p.y); Print(p.z); Print(p.vel_x); Print(p.vel_y); Print(p.objectId); Print(p.amplitude);
        std::printf("\n");
    }
    for (int c = 0; c < output->Num_clusters; c++) {
        std::printf("2,%d,%d", scan, c);
        for (float v : output->centroids[c]) Print(v);
        for (float v : output->avg_velocity[c]) Print(v);
        Print(output->amplitudes[c]);
        std::printf("\n");
    }
}

static void Listed(int scan, const std::vector<RadarReturn>& in) {
    for (size_t i = 0; i < in.size(); i++) {
        const RadarReturn& r = in[i];
        std::printf("3,%d,%zu", scan, i);
        Print(r.range); Print(r.azimuth); Print(r.elevation);
        for (float v : r.doppler_velocity) Print(v);
        Print(r.amplitude); Print(r.objectId);
        std::printf("\n");
    }
    Run(scan, in);
}

static RadarReturn Hit(float range, float azimuth, float elevation, float amplitude, float id, int source) {
    RadarReturn r{};
    r.range = range; r.azimuth = azimuth; r.elevation = elevation;
    r.doppler_velocity[0] = 0.5f * float(source) - 1.f;
    r.doppler_velocity[1] = -0.25f * float(source);
    r.doppler_velocity[2] = float(source);
    r.amplitude = amplitude; r.objectId = id;
    return r;
}

static void Dbscan(int c, std::vector<vec3f> points, float eps, unsigned int min) {
    DBSCAN dbscan;
    int code = dbscan.Run(&points, eps, min);
    auto clusters = dbscan.getClusters();
    std::printf("4,%d,%.17g,%u,%d,%zu\n", c, (double)eps, min, code, clusters.size());
    for (size_t k = 0; k < clusters.size(); k++)
        for (size_t j = 0; j < clusters[k].size(); j++)
            std::printf("5,%d,%zu,%zu,%u\n", c, k, j, clusters[k][j]);
}

// The call of ClusterRadarReturns on a bin, here on the indices of a bin.
static void Shuffle(size_t n) {
    std::vector<uint32_t> items(n);
    std::iota(items.begin(), items.end(), 0u);
    auto rng = std::default_random_engine{};
    std::shuffle(std::begin(items), std::end(items), rng);
    uint32_t checksum = 0;
    for (size_t k = 0; k < n; k++)
        checksum += uint32_t(k + 1) * items[k];
    std::printf("6,%zu,%u", n, checksum);
    for (size_t k = 0; k < std::min<size_t>(n, 8); k++)
        std::printf(",%u", items[k]);
    std::printf("\n");
}

int main() {
    const float above = std::nextafter(13.f, 14.f);
    // Exact distance 1 links, one float step above does not. Duplicates, zero
    // amplitude, a negative and a fractional object ID, and an isolated point.
    std::vector<RadarReturn> s0 = {
        Hit(10.f, 0.f, 0.f, 1.f, 1.f, 0),    Hit(11.f, 0.f, 0.f, 2.f, 1.f, 1),
        Hit(12.f, 0.f, 0.f, 0.5f, 2.7f, 2),  Hit(above, 0.f, 0.f, 1.f, 2.f, 3),
        Hit(14.f, 0.f, 0.f, 3.f, 2.f, 4),    Hit(30.f, 0.5f, 0.1f, 1.f, -3.f, 5),
        Hit(12.f, 0.f, 0.f, 1.f, 0.f, 6),    Hit(5.f, 0.f, 0.f, 0.f, 1.f, 7),
        Hit(5.f, -0.2f, 0.f, 1.f, 1.f, 8),   Hit(5.f, -0.2f, 0.f, 1.f, 4.f, 9),
        Hit(40.f, 3.f, -1.f, 2.f, 1.f, 10),  Hit(40.5f, 3.f, -1.f, 2.f, 1.f, 11),
    };
    Listed(0, s0);
    Listed(1, {Hit(1.f, 0.f, 0.f, 0.f, 1.f, 0), Hit(2.f, 0.f, 0.f, 0.f, 0.f, 1)});
    // Return 0 sets a plane x = X of the tree; return 2 lies at exactly 1 m in front of it and return 1 on it,
    // so the tree skips return 1 in the query of return 2 (Kdtree.cpp:156) and return 2 is not a core point.
    const float plane = 10.f * std::cos(0.5f);
    Listed(6, {Hit(10.f, 0.5f, 0.f, 1.f, 1.f, 0), Hit(plane, 0.f, 0.f, 1.f, 1.f, 1), Hit(plane - 1.f, 0.f, 0.f, 1.f, 1.f, 2)});
    const int counts[] = {0, 0, 600, 10000, 40001, 50000};
    for (int scan = 2; scan < 6; scan++) {
        std::vector<RadarReturn> in;
        for (int i = 0; i < counts[scan]; i++)
            in.push_back(Input(scan, i));
        Run(scan, in);
    }
    std::vector<vec3f> line;
    for (int i = 0; i < 9; i++)
        line.push_back(vec3f{{0.5f * float(i % 5), float(i / 5), 0.f}});
    line.push_back(vec3f{{0.5f, 0.f, 0.f}});
    Dbscan(0, line, 0.5f, 1);
    Dbscan(1, line, 0.5f, 2);
    Dbscan(2, line, 0.5f, 3);
    Dbscan(3, line, 1.25f, 4);
    Dbscan(4, {}, 1.f, 1);
    Dbscan(5, line, 1.f, 0);
    Dbscan(6, line, 0.49999997f, 1);
    // Point 1 lies at exactly epsilon behind the plane x = 0 of point 0 as seen from point 2.
    Dbscan(7, {vec3f{{0.f, 5.f, 5.f}}, vec3f{{0.f, 0.f, 0.f}}, vec3f{{-1.f, 0.f, 0.f}}}, 1.f, 1);
    for (size_t n : {1, 2, 3, 4, 5, 6, 7, 10, 11, 10001, 20000, 20001, 46340, 46341, 50000, 100001})
        Shuffle(n);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O2 -g0 -DNDEBUG -DChApiEXPORT= -DChApiIMPORT= -fno-access-control -ffp-contract=off \
    -include "$out/prelude.h" -I"$out" -I"$root/src" -I"$build" -isystem "$eigen" \
    "$out/process.cpp" "$sensor/filters/ChFilterRadarProcess.cpp" "$sensor/utils/Dbscan.cpp" \
    "$sensor/utils/Kdtree.cpp" "$sensor/filters/ChFilter.cpp" "$sensor/sensors/ChRadarSensor.cpp" \
    "$sensor/sensors/ChSensor.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/process"
"$out/process" > "$out/cpp.csv"
