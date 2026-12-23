#!/usr/bin/env bash
# Usage: bash src/tests/rust/sensor-image-compare.sh BUILD OUT
# Compile the header-only ChSensorImageCompare.h and compare RGBA8 image pairs
# that image() below makes from integer formulas: offsets, an equal pair, a
# threshold of zero with full-scale and alpha differences, sizes that disagree
# and a zero width. The header needs the RGBA8 buffer of a ray tracing
# back-end, so the Vulkan branch of ChSensorBuffer.h is read once.
# Headerless cpp.csv rows:
#   0, case, valid, width, height, threshold, rmse 4, mae 4, max_abs 4, bias 4,
#      rmse_rgb, mae_rgb, max_abs_rgb, bias_rgb, psnr_rgb (-1 for infinity),
#      frac_over_threshold
#   1, case, gain index, byte count (-1 for nullptr), bytes of MakeAbsDiffRGBA8
#   2, case, line number, character codes of a line of PrintImageCompareResult
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
mkdir -p "$out/chrono_sensor"
printf '#include "chrono/ChConfig.h"\n#define CHRONO_HAS_VULKAN_RT\n' > "$out/chrono_sensor/ChConfigSensor.h"
cat > "$out/compare.cpp" <<'CPP'
#include <cstdio>
#include <sstream>
#include "chrono_sensor/utils/ChSensorImageCompare.h"
using namespace chrono::sensor;

static UserRGBA8BufferPtr Image(int kind, unsigned int w, unsigned int h) {
    auto b = std::make_shared<SensorHostRGBA8Buffer>();
    b->Width = w;
    b->Height = h;
    b->Buffer = std::shared_ptr<PixelRGBA8[]>(new PixelRGBA8[w * h > 0 ? w * h : 1]);
    for (unsigned int i = 0; i < w * h; i++) {
        unsigned int v[4];
        for (unsigned int c = 0; c < 4; c++) {
            if (kind == 0) v[c] = (i * 37 + c * 11) % 256;
            if (kind == 1) v[c] = (i * 37 + c * 11 + (i % 3) * (c + 1)) % 256;
            if (kind == 2) v[c] = (i + c) % 2 == 0 ? 255 : 0;
            if (kind == 3) v[c] = c == 3 ? 7 : (i * 101 + c * 53) % 256;
        }
        b->Buffer[i] = PixelRGBA8{(uint8_t)v[0], (uint8_t)v[1], (uint8_t)v[2], (uint8_t)v[3]};
    }
    return b;
}

static void Case(int k, UserRGBA8BufferPtr a, UserRGBA8BufferPtr b, unsigned int threshold) {
    ImageCompareResult r = CompareRGBA8(a, b, threshold);
    std::printf("0,%d,%d,%u,%u,%u", k, (int)r.valid, r.width, r.height, r.threshold);
    for (const double* f : {r.rmse, r.mae, r.max_abs, r.bias})
        for (int c = 0; c < 4; c++) std::printf(",%.17g", f[c]);
    const double psnr = std::isinf(r.psnr_rgb) ? -1. : r.psnr_rgb;
    for (double v : {r.rmse_rgb, r.mae_rgb, r.max_abs_rgb, r.bias_rgb, psnr, r.frac_over_threshold})
        std::printf(",%.17g", v);
    std::printf("\n");
    const float gains[] = {1.f, 2.5f, -1.f, 0.3f};
    for (int g = 0; g < 4; g++) {
        auto d = MakeAbsDiffRGBA8(a, b, gains[g]);
        if (!d) { std::printf("1,%d,%d,-1\n", k, g); continue; }
        std::printf("1,%d,%d,%u", k, g, 4 * d->Width * d->Height);
        for (unsigned int i = 0; i < d->Width * d->Height; i++)
            std::printf(",%u,%u,%u,%u", d->Buffer[i].R, d->Buffer[i].G, d->Buffer[i].B, d->Buffer[i].A);
        std::printf("\n");
    }
    std::ostringstream os;
    PrintImageCompareResult(os, r, k % 2 ? "case" : "");
    std::istringstream lines(os.str());
    std::string line;
    for (int n = 0; std::getline(lines, line); n++) {
        std::printf("2,%d,%d", k, n);
        for (unsigned char ch : line) std::printf(",%u", ch);
        std::printf("\n");
    }
}

int main() {
    Case(0, Image(1, 3, 2), Image(0, 3, 2), 2);
    Case(1, Image(0, 4, 3), Image(0, 4, 3), 2);
    Case(2, Image(2, 5, 1), Image(3, 5, 1), 0);
    Case(3, Image(3, 7, 9), Image(1, 7, 9), 200);
    Case(4, Image(0, 3, 2), Image(0, 2, 3), 2);
    Case(5, Image(0, 0, 5), Image(0, 0, 5), 2);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O2 -g0 -DNDEBUG -DChApiEXPORT= -DChApiIMPORT= -ffp-contract=off \
    -I"$out" -I"$root/src" -I"$build" "$out/compare.cpp" -o "$out/image-compare"
"$out/image-compare" > "$out/cpp.csv"
