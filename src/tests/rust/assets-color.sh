#!/usr/bin/env bash
# Usage: bash assets-color.sh BUILD OUT (shared Chrono_core)
# ChColor and ChColormap. Each row starts with a step:
#   0: default rgb; 1: rgb, RGB2HSV; 2: hsv, HSV2RGB; 3: rgb1, rgb2, f, Interp;
#   4: rgb1, rgb2, Mix; 5: type, value, vmin, vmax, Get(value), Get(value, vmin, vmax);
#   6: type, string (0 GetTypeAsString, 1 data file, 2 image file), its bytes.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/assets-color.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/assets/ChColor.h"
#include "chrono/assets/ChColormap.h"
#include "chrono/core/ChDataPath.h"
#include <array>
#include <iomanip>
#include <iostream>
#include <string>
#include <vector>

using namespace chrono;

void rgb(const ChColor& c) { std::cout << ',' << (double)c.R << ',' << (double)c.G << ',' << (double)c.B; }

void text(int type, int which, const std::string& s) {
    std::cout << "6," << type << ',' << which;
    for (unsigned char b : s)
        std::cout << ',' << (int)b;
    std::cout << '\n';
}

int main(int argc, char** argv) {
    SetChronoDataPath(std::string(argv[1]) + "/data/");
    std::cout << std::setprecision(17);
    std::cout << 0;
    rgb(ChColor());
    std::cout << '\n';
    std::vector<ChColor> colors{{0, 0, 0},       {1, 1, 1},         {0.5f, 0.5f, 0.5f}, {1, 0, 0},
                                {0, 1, 0},       {0, 0, 1},         {0.2f, 0.4f, 0.8f}, {0.9f, 0.1f, 0.3f},
                                {0.3f, 0.9f, 0.1f}, {1, 0.5f, 0.5f}, {0.25f, 0.25f, 0.75f}, {0.8f, 0.8f, 0.1f},
                                {0.6f, 0.2f, 0.6f}, {0.1f, 0.7f, 0.7f}};
    for (auto& c : colors) {
        auto h = ChColor::RGB2HSV(c);
        std::cout << 1;
        rgb(c);
        std::cout << ',' << (double)h[0] << ',' << (double)h[1] << ',' << (double)h[2] << '\n';
    }
    for (auto h : std::vector<ChVector3f>{{-30, 1, 1},   {0, 1, 1},      {45, 0.5f, 0.8f}, {120, 1, 0.5f},
                                          {200, 0.3f, 0.9f}, {300, 0.7f, 0.6f}, {359.9f, 1, 1}, {360, 1, 1},
                                          {720, 0.5f, 0.5f}, {1000, 0.9f, 0.4f}, {90, 0, 0.7f}, {59.99f, 0.25f, 1},
                                          {240, 1, 1},   {170, 0.6f, 0.3f}}) {
        std::cout << 2 << ',' << (double)h[0] << ',' << (double)h[1] << ',' << (double)h[2];
        rgb(ChColor::HSV2RGB(h));
        std::cout << '\n';
    }
    for (double f : {-0.5, 0.0, 0.3, 0.5, 1.0, 1.5}) {
        std::cout << 3;
        rgb(colors[6]);
        rgb(colors[7]);
        std::cout << ',' << f;
        rgb(ChColor::Interp(colors[6], colors[7], f));
        std::cout << '\n';
    }
    for (size_t i = 0; i + 1 < colors.size(); i += 2) {
        std::cout << 4;
        rgb(colors[i]);
        rgb(colors[i + 1]);
        rgb(ChColor::Mix(colors[i], colors[i + 1]));
        std::cout << '\n';
    }
    for (int t = 0; t < 12; t++) {
        auto type = static_cast<ChColormap::Type>(t);
        ChColormap map(type);
        for (auto v : std::vector<std::array<double, 3>>{{-0.1, 0, 1}, {0, 0, 1}, {0.001, 0, 1}, {0.25, 0, 1},
                                                          {0.5, 0, 1}, {0.777, 0, 1}, {1, 0, 1}, {1.2, 0, 1},
                                                          {3, 2, 7}, {5, 10, 0}, {0.3, 0.3, 0.3}}) {
            std::cout << 5 << ',' << t << ',' << v[0] << ',' << v[1] << ',' << v[2];
            rgb(map.Get(v[0]));
            rgb(map.Get(v[0], v[1], v[2]));
            std::cout << '\n';
        }
    }
    for (int t = 0; t < 12; t++) {
        auto type = static_cast<ChColormap::Type>(t);
        text(t, 0, ChColormap::GetTypeAsString(type));
        text(t, 1, ChColormap::GetDataFilename(type));
        text(t, 2, ChColormap::GetImageFilename(type));
    }
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$root" > "$out/cpp.csv"
