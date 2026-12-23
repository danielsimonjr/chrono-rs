#!/usr/bin/env bash
# Usage: bash src/tests/rust/metal-despeckle.sh BUILD OUT
# The despeckle pass `denoiseMain` of the Metal back-end of Chrono::Sensor. Its Metal Shading Language source is cut
# from metal/shaders/ChMetalRTShaderMSL.h as it is and compiled as C++ for the host, against a stand-in for the few MSL types
# and functions it uses (float3, float4, int2, uint2, min, max, clamp, mix as the MSL specification defines them, and
# textures that read and write RGBA floats). Unsuffixed literals are float as in MSL (-fsingle-precision-constant).
# Metal compiles with fast math by default; the host evaluates each operation in IEEE f32 without contraction.
# BUILD names only the C++ compiler (CMAKE_CXX_COMPILER of its cache). Headerless OUT/metal-despeckle.csv:
#   0,case,width,height,RGBA values...   the input image, rows from the top
#   1,case,RGBA values...                the output image
set -euo pipefail
build=$(realpath "${1:?Provide a configured Chrono build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=${CXX:-$(setting CMAKE_CXX_COMPILER)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/metal-despeckle.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
shader="$root/src/chrono_sensor/metal/shaders/ChMetalRTShaderMSL.h"
sed -n '/^kernel void denoiseMain/,/^}/p' "$shader" > "$tmp/kernel.inc"
test "$(grep -c 'kernel void denoiseMain' "$tmp/kernel.inc")" = 1
cat > "$tmp/main.cpp" <<'CPP'
#include <cmath>
#include <cstdio>
#include <vector>
namespace metal {
struct int2 {
    int x, y;
    int2(int a, int b) : x(a), y(b) {}
};
struct uint2 {
    unsigned x, y;
    uint2(unsigned a, unsigned b) : x(a), y(b) {}
    explicit uint2(int2 v) : x(unsigned(v.x)), y(unsigned(v.y)) {}
};
struct float3 {
    float x, y, z;
    float3() = default;
    explicit float3(float v) : x(v), y(v), z(v) {}
    float3(float a, float b, float c) : x(a), y(b), z(c) {}
};
inline float3 operator+(float3 a, float3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline float3 operator-(float3 a, float3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline float3 operator*(float3 a, float b) { return {a.x * b, a.y * b, a.z * b}; }
inline float3& operator+=(float3& a, float3 b) { return a = a + b; }
inline float3& operator/=(float3& a, float b) { a.x /= b; a.y /= b; a.z /= b; return a; }
struct float4 {
    float3 rgb;
    float a;
    float4(float3 c, float alpha) : rgb(c), a(alpha) {}
};
// fmin and fmax are the MSL min and max of floats.
inline float min(float a, float b) { return std::fmin(a, b); }
inline float max(float a, float b) { return std::fmax(a, b); }
inline float3 min(float3 a, float3 b) { return {min(a.x, b.x), min(a.y, b.y), min(a.z, b.z)}; }
inline float3 max(float3 a, float3 b) { return {max(a.x, b.x), max(a.y, b.y), max(a.z, b.z)}; }
inline float clamp(float v, float low, float high) { return min(max(v, low), high); }
inline int clampi(int v, int low, int high) { return v < low ? low : (v > high ? high : v); }
inline int2 clamp(int2 v, int2 low, int2 high) { return {clampi(v.x, low.x, high.x), clampi(v.y, low.y, high.y)}; }
// mix(x, y, a) = x + (y - x) * a
inline float3 mix(float3 x, float3 y, float a) { return x + (y - x) * a; }
namespace access { struct read {}; struct write {}; }
template <class T, class A>
struct texture2d {
    std::vector<float>* data;
    unsigned width;
    float4 read(uint2 p) const {
        const float* v = &(*data)[4 * (p.y * width + p.x)];
        return {float3(v[0], v[1], v[2]), v[3]};
    }
    void write(float4 c, uint2 p) const {
        float* v = &(*data)[4 * (p.y * width + p.x)];
        v[0] = c.rgb.x; v[1] = c.rgb.y; v[2] = c.rgb.z; v[3] = c.a;
    }
};
#define kernel
#define constant
#pragma GCC diagnostic ignored "-Wattributes"
#include "kernel.inc"
}  // namespace metal
using namespace metal;
FILE* out;
unsigned state = 12345;
float next() {
    state = state * 1103515245u + 12345u;
    return float((state >> 8) % 10000) / 10000.f;
}
void Run(int id, unsigned w, unsigned h, int kind) {
    std::vector<float> in(4 * w * h), dst(4 * w * h, -1.f);
    for (unsigned i = 0; i < w * h; i++) {
        float base = kind == 0 ? 0.4f : (kind == 1 ? 0.3f + 0.01f * next() : next());
        for (int c = 0; c < 3; c++) in[4 * i + c] = base + 0.05f * c;
        in[4 * i + 3] = 0.5f + i;
    }
    if (kind == 1) {  // isolated speckles on a smooth field
        in[4 * (w * h / 2)] = 8.f;
        in[4 * (w * h / 3) + 1] = -2.f;
    }
    texture2d<float, access::read> a{&in, w};
    texture2d<float, access::write> b{&dst, w};
    uint2 dims{w, h};
    for (unsigned y = 0; y < h; y++)
        for (unsigned x = 0; x < w; x++) denoiseMain(uint2{x, y}, a, b, dims);
    fprintf(out, "0,%d,%u,%u", id, w, h);
    for (float v : in) fprintf(out, ",%.17g", v);
    fprintf(out, "\n1,%d", id);
    for (float v : dst) fprintf(out, ",%.17g", v);
    fputc('\n', out);
}
int main(int, char** argv) {
    out = fopen(argv[1], "w");
    Run(0, 1, 1, 2);    // one pixel: its own neighbours
    Run(1, 1, 9, 2);    // one column
    Run(2, 9, 1, 2);    // one row
    Run(3, 8, 6, 0);    // flat: left as it is
    Run(4, 11, 7, 1);   // smooth field with two speckles
    Run(5, 16, 12, 2);  // noise: every blend factor up to 0.9
    fclose(out);
}
CPP
"$compiler" -std=c++17 -O1 -ffp-contract=off -fsingle-precision-constant -I"$tmp" "$tmp/main.cpp" -o "$tmp/main"
"$tmp/main" "$out/metal-despeckle.csv"
