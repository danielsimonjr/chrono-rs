#!/usr/bin/env bash
# Usage: bash src/tests/rust/sensor-save.sh BUILD OUT (shared Chrono_core)
# Compile the actual ChFilterSave, ChFilterSavePtCloud and ChFilterRadarSavePC
# with the host code of the Vulkan back-end and stb_image_write, feed them
# generated buffers and print every file they write. The point cloud filters
# get their buffers directly, so the type information of the lidar and radar
# sensors, which only their Initialize needs, stays unresolved.
# Headerless cpp.csv rows: case, file name, size in bytes, bytes in hex.
# Cases: 0 R8 PNG 37x23, 1 RGBA8 PNG 150x60, 2 semantic PNG 9x7,
# 3 RGBA16 binary 5x3, 4 depth binary 7x4, 5 point cloud CSV, 6 radar CSV,
# 7 second R8 frame (frame numbering), 8 RGBA8 PNG 104x88 of hashed bytes whose
# rows 81 to 87 repeat rows 3 to 9: Paeth ties and matches near the 32 KiB window.
# Rows of paths.csv: filter (0 ChFilterSave, 1 ChFilterSavePtCloud), path of the constructor, path of ChangeDataPath
# after the first frame ("-" without), and the files that three Apply calls write, relative to the working directory.
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
sensor=$root/src/chrono_sensor
mkdir -p "$out/chrono_sensor" "$out/files"
# The host code of ChFilterSave without a GPU: the Vulkan back-end branch.
printf '#include "chrono/ChConfig.h"\n#define CHRONO_HAS_VULKAN_RT\n' > "$out/chrono_sensor/ChConfigSensor.h"
cat > "$out/save.cpp" <<'CPP'
#include <cstdio>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <filesystem>
#include <iterator>
#include <set>
#include <vector>
#include "chrono_sensor/filters/ChFilterRadarSavePC.h"
#include "chrono_sensor/filters/ChFilterSave.h"
#include "chrono_sensor/filters/ChFilterSavePtCloud.h"

using namespace chrono;
using namespace chrono::sensor;

// Byte pattern shared with the Rust test: ramps, flat tiles and repeats.
unsigned char Pattern(int x, int y, int c) {
    if ((x / 16 + y / 10) % 3 == 0)
        return (unsigned char)(200 + c);
    return (unsigned char)((x * 37 + y * 11 + c * 101 + (x / 8) * (y / 5) * 3) % 256);
}

// Hashed bytes; rows from 80 on repeat the rows 78 above.
unsigned char Hashed(int x, int y, int c) {
    unsigned int k = ((y >= 80 ? y - 78 : y) * 104 + x) * 4 + c;
    return (unsigned char)((k * 2654435761u) >> 24);
}

void Dump(int id, const std::string& path, const std::string& name) {
    std::ifstream f(path + name, std::ios::binary);
    std::vector<unsigned char> bytes((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
    std::cout << id << ',' << name << ',' << bytes.size() << ',';
    for (auto b : bytes)
        std::cout << std::hex << std::setw(2) << std::setfill('0') << int(b);
    std::cout << std::dec << '\n';
}

template <class Buffer, class Pixel>
std::shared_ptr<Buffer> Image(int w, int h, int channels) {
    auto b = chrono_types::make_shared<Buffer>();
    b->Width = w;
    b->Height = h;
    b->Buffer = std::shared_ptr<Pixel[]>(new Pixel[w * h]);
    auto bytes = reinterpret_cast<unsigned char*>(b->Buffer.get());
    for (int y = 0; y < h; y++)
        for (int x = 0; x < w; x++)
            for (int c = 0; c < channels; c++)
                bytes[(y * w + x) * channels + c] = Pattern(x, y, c);
    return b;
}

template <class Buffer>
void Save(int id, const std::string& dir, std::shared_ptr<SensorBuffer> buffer, const std::string& name) {
    ChFilterSave save(dir);
    save.Initialize(nullptr, buffer);
    save.Apply();
    Dump(id, dir, name);
}

// The files of three frames in an empty working directory.
void Paths(std::ostream& out, int kind, const std::string& path, const std::string& later) {
    static int number = 0;
    const auto home = std::filesystem::current_path();
    const auto work = home / ("paths" + std::to_string(number++));
    std::filesystem::create_directories(work / "new");
    std::filesystem::current_path(work);
    std::shared_ptr<SensorBuffer> image = Image<SensorDeviceR8Buffer, char>(2, 2, 1);
    ChFilterSave save(path);
    ChFilterSavePtCloud points(path);
    if (kind == 0) {
        save.Initialize(nullptr, image);
    } else {
        auto cloud = chrono_types::make_shared<SensorDeviceXYZIBuffer>();
        cloud->Buffer = std::shared_ptr<PixelXYZI[]>(new PixelXYZI[1]());
        cloud->Beam_return_count = 1;
        points.m_buffer_in = cloud;
    }
    out << kind << ',' << path << ',' << later;
    std::set<std::string> seen;
    for (int frame = 0; frame < 3; frame++) {
        if (frame == 1 && later != "-")
            save.ChangeDataPath(later);
        kind == 0 ? save.Apply() : points.Apply();
        for (auto& f : std::filesystem::recursive_directory_iterator(".")) {
            auto name = std::filesystem::relative(f.path()).generic_string();
            if (f.is_regular_file() && seen.insert(name).second)
                out << ',' << name;
        }
    }
    out << '\n';
    std::filesystem::current_path(home);
}

int main(int argc, char** argv) {
    {
        std::ofstream paths(argv[2]);
        for (const char* path : {"", "a", "a/", "a/b"})
            Paths(paths, 0, path, "-");
        for (const char* later : {"", "new/", "new"})
            Paths(paths, 0, "a", later);
        for (const char* path : {"", "new/", "new", "new/scan_"})
            Paths(paths, 1, path, "-");
    }
    const std::string dir = std::string(argv[1]) + "/";
    {
        ChFilterSave save(dir + "r8");
        std::shared_ptr<SensorBuffer> buffer = Image<SensorDeviceR8Buffer, char>(37, 23, 1);
        save.Initialize(nullptr, buffer);
        save.Apply();
        Dump(0, dir + "r8/", "frame_0.png");
        save.Apply();
        Dump(7, dir + "r8/", "frame_1.png");
    }
    Save<SensorDeviceRGBA8Buffer>(1, dir + "rgba8/", Image<SensorDeviceRGBA8Buffer, PixelRGBA8>(150, 60, 4), "frame_0.png");
    Save<SensorHostSemanticBuffer>(2, dir + "semantic/", Image<SensorHostSemanticBuffer, PixelSemantic>(9, 7, 4), "frame_0.png");
    {
        auto hashed = Image<SensorDeviceRGBA8Buffer, PixelRGBA8>(104, 88, 4);
        auto bytes = reinterpret_cast<unsigned char*>(hashed->Buffer.get());
        for (int y = 0; y < 88; y++)
            for (int x = 0; x < 104; x++)
                for (int c = 0; c < 4; c++)
                    bytes[(y * 104 + x) * 4 + c] = Hashed(x, y, c);
        Save<SensorDeviceRGBA8Buffer>(8, dir + "hashed/", hashed, "frame_0.png");
    }
    Save<SensorDeviceRGBA16Buffer>(3, dir + "rgba16/", Image<SensorDeviceRGBA16Buffer, PixelRGBA16>(5, 3, 8), "frame_0.bin");
    Save<SensorDeviceDepthBuffer>(4, dir + "depth/", Image<SensorDeviceDepthBuffer, PixelDepth>(7, 4, 4), "frame_0.bin");
    {
        auto cloud = chrono_types::make_shared<SensorDeviceXYZIBuffer>();
        cloud->Width = 4;
        cloud->Height = 2;
        cloud->Buffer = std::shared_ptr<PixelXYZI[]>(new PixelXYZI[8]);
        for (int i = 0; i < 8; i++)
            cloud->Buffer[i] = {i * 0.37f - 1.f, i * i * 1.5e-3f, -i * 123.456f, i / 7.f};
        cloud->Beam_return_count = 6;  // only the returns are written
        ChFilterSavePtCloud save(dir);
        save.m_buffer_in = cloud;  // Initialize needs a lidar; -fno-access-control
        save.Apply();
        Dump(5, dir, "frame_0.csv");
    }
    {
        auto radar = chrono_types::make_shared<SensorDeviceRadarXYZBuffer>();
        radar->Width = 3;
        radar->Height = 1;
        radar->Buffer = std::shared_ptr<RadarXYZReturn[]>(new RadarXYZReturn[3]);
        for (int i = 0; i < 3; i++)
            radar->Buffer[i] = {i * 2.5f, -i * 1e-4f, 1e7f * i, 0.5f, -i * 3.f, i / 3.f, 12.75f * i, float(i + 1)};
        radar->Beam_return_count = 3;
        ChFilterRadarSavePC save(dir + "radar_");
        save.m_buffer_in = radar;
        save.Apply();
        Dump(6, dir, "radar_frame_0.csv");
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O2 -g0 -DNDEBUG -DChApiEXPORT= -DChApiIMPORT= -fno-access-control \
    -I"$out" -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" \
    "$out/save.cpp" "$sensor/filters/ChFilterSave.cpp" "$sensor/filters/ChFilterSavePtCloud.cpp" \
    "$sensor/filters/ChFilterRadarSavePC.cpp" "$sensor/filters/ChFilter.cpp" "$sensor/sensors/ChSensor.cpp" \
    "$root/src/chrono_thirdparty/stb/stb_image_write.cpp" \
    -Wl,--unresolved-symbols=ignore-in-object-files -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/save"
(cd "$out/files" && "$out/save" "$out/files" "$out/paths.csv" > "$out/cpp.csv")
