#!/usr/bin/env bash
# Usage: bash src/tests/rust/metal-post.sh BUILD OUT
# `cameraPost`, the last step of the color camera of the Metal back-end of Chrono::Sensor: exposure, vignette, gamma and
# sensor noise. The struct Uniforms, cameraRngKey, pcg, rndf, gaussf, cameraPost and the start value of the random numbers
# of a pixel in computeMain are cut from metal/shaders/ChMetalRTShaderMSL.h and compiled as C++ for the host, against a
# stand-in for the few MSL types and functions they use. Unsuffixed literals are float as in MSL
# (-fsingle-precision-constant). One edit: `float3(gaussf(seed),...)` gets braces, because C++ leaves the order of
# function arguments open and MSL (Clang) draws from left to right.
# Metal compiles with fast math by default; the host evaluates each operation in IEEE f32 without contraction.
# The compiler must be GCC: Clang ignores -fsingle-precision-constant, and the double literals then change the noise.
# BUILD names only the C++ compiler (CMAKE_CXX_COMPILER of its cache). Headerless OUT/metal-post.csv:
#   0,case,width,height,exposure,vignette,gamma,noise,seedLow,seedHigh,RGB values...   linear light, rows from the bottom
#   1,case,RGB values...                                                               the image
set -euo pipefail
build=$(realpath "${1:?Provide a configured Chrono build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=${CXX:-$(setting CMAKE_CXX_COMPILER)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/metal-post.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
shader="$root/src/chrono_sensor/metal/shaders/ChMetalRTShaderMSL.h"
{
    sed -n '/^struct Uniforms {/,/^};/p' "$shader"
    sed -n '/^static inline uint cameraRngKey(/,/^}/p' "$shader"
    grep -E '^static inline (uint pcg|float rndf|float gaussf)\(' "$shader"
    sed -n '/^static inline float3 cameraPost(/,/^}/p' "$shader"
} > "$tmp/whole.inc"
sed 's/float3(gaussf(seed),gaussf(seed),gaussf(seed))/float3{gaussf(seed),gaussf(seed),gaussf(seed)}/' "$tmp/whole.inc" > "$tmp/post.inc"
test "$(diff "$tmp/whole.inc" "$tmp/post.inc" | grep -c '^>')" = 1
grep -o 'uint pseed=[^;]*;' "$shader" > "$tmp/seed.inc"
test "$(wc -l < "$tmp/seed.inc")" = 1
cat > "$tmp/main.cpp" <<'CPP'
#include <cmath>
#include <cstdio>
#include <vector>
namespace metal {
typedef unsigned uint;
struct uint2 {
    uint x, y;
};
struct float2 {
    float x, y;
    float2(float a, float b) : x(a), y(b) {}
};
struct float3 {
    float x, y, z;
    float3() = default;
    float3(float a, float b, float c) : x(a), y(b), z(c) {}
};
typedef float3 packed_float3;
inline float2 operator+(float2 a, float b) { return {a.x + b, a.y + b}; }
inline float2 operator-(float2 a, float b) { return {a.x - b, a.y - b}; }
inline float2 operator*(float2 a, float b) { return {a.x * b, a.y * b}; }
inline float2 operator/(float2 a, float2 b) { return {a.x / b.x, a.y / b.y}; }
inline float dot(float2 a, float2 b) { return a.x * b.x + a.y * b.y; }
inline float3 operator*(float3 a, float b) { return {a.x * b, a.y * b, a.z * b}; }
inline float3& operator*=(float3& a, float b) { return a = a * b; }
inline float3& operator+=(float3& a, float3 b) { a.x += b.x; a.y += b.y; a.z += b.z; return a; }
// fmin and fmax are the MSL min and max of floats.
inline float min(float a, float b) { return std::fmin(a, b); }
inline float max(float a, float b) { return std::fmax(a, b); }
inline float3 max(float3 a, float b) { return {max(a.x, b), max(a.y, b), max(a.z, b)}; }
inline float clamp(float v, float low, float high) { return min(max(v, low), high); }
inline float3 clamp(float3 v, float low, float high) { return {clamp(v.x, low, high), clamp(v.y, low, high), clamp(v.z, low, high)}; }
inline float3 pow(float3 v, float e) { return {std::pow(v.x, e), std::pow(v.y, e), std::pow(v.z, e)}; }
inline float sqrt(float v) { return std::sqrt(v); }
inline float log(float v) { return std::log(v); }
inline float cos(float v) { return std::cos(v); }
#define constant const
#define thread
#include "post.inc"
inline uint start(uint2 tid, const Uniforms& u) {
#include "seed.inc"
    return pseed;
}
}  // namespace metal
using namespace metal;
FILE* out;
unsigned state = 12345;
float next() {
    state = state * 1103515245u + 12345u;
    return float((state >> 8) % 10000) / 10000.f;
}
void Run(int id, uint w, uint h, float exposure, float vignette, float gamma, float noise, uint low, uint high) {
    Uniforms u{};
    u.width = w;
    u.height = h;
    u.exposure = exposure;
    u.vignette = vignette;
    u.gamma = gamma;
    u.noiseSigma = noise;
    u.rngSeedLo = low;
    u.rngSeedHi = high;
    fprintf(out, "0,%d,%u,%u,%.17g,%.17g,%.17g,%.17g,%u,%u", id, w, h, exposure, vignette, gamma, noise, low, high);
    std::vector<float3> pixels;
    for (uint i = 0; i < w * h; i++) {
        float r = 1.25f * next(), g = 1.25f * next(), b = 1.25f * next() - 0.05f;
        pixels.push_back({r, g, b});
        fprintf(out, ",%.17g,%.17g,%.17g", r, g, b);
    }
    fprintf(out, "\n1,%d", id);
    for (uint i = 0; i < w * h; i++) {
        uint2 tid{i % w, i / w};
        uint seed = start(tid, u);
        float3 c = cameraPost(pixels[i], tid, u, seed);
        fprintf(out, ",%.17g,%.17g,%.17g", c.x, c.y, c.z);
    }
    fputc('\n', out);
}
int main(int, char** argv) {
    out = fopen(argv[1], "w");
    Run(0, 7, 5, 1, 0, 2.2f, 0, 0, 0);              // the defaults of the scene: gamma only
    Run(1, 7, 5, 0.35f, 0, 1, 0, 0, 0);             // exposure in linear light
    Run(2, 8, 5, 1, 0.3f, 1, 0, 0, 0);              // vignette
    Run(3, 9, 4, 1, 0.9f, 2.2f, 0, 0, 0);           // vignette that leaves the corners black
    Run(4, 1, 1, 0.5f, 0.8f, 2.2f, 0, 0, 0);        // one pixel, at the center
    Run(5, 8, 6, 0.4f, 0, 1, 0.1f, 1234567, 0);     // noise
    Run(6, 8, 6, 0.4f, 0, 1, 0.1f, 1234567, 89);    // the high half of the seed
    Run(7, 12, 9, 0.6f, 0.25f, 1.8f, 0.03f, 4000000000u, 3000000000u);  // all four
    Run(8, 3, 2, 1, 0, 0.001f, 0, 0, 0);            // a gamma below 0.01 is 0.01
    fclose(out);
}
CPP
"$compiler" -std=c++17 -O1 -ffp-contract=off -fsingle-precision-constant -I"$tmp" "$tmp/main.cpp" -o "$tmp/main"
"$tmp/main" "$out/metal-post.csv"
