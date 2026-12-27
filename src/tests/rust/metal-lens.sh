#!/usr/bin/env bash
# Usage: bash src/tests/rust/metal-lens.sh BUILD OUT
# The thin lens of the color camera of the Metal back-end of Chrono::Sensor. The block `if(u.apertureR>0.0 ...)` of
# computeMain, struct Uniforms, camRayDir, pcg and rndf are cut from metal/shaders/ChMetalRTShaderMSL.h and compiled as C++
# for the host, against a stand-in for the few MSL types and functions they use, as metal-post.sh does.
# BUILD names only the C++ compiler (GCC, for -fsingle-precision-constant). Headerless OUT/metal-lens.csv, one ray a row:
#   right, up, forward and position of the camera, aperture radius, focal distance, image coordinates nx and ny, the two
#   random numbers, direction of the pinhole ray, origin and direction of the ray of the lens. nx carries the aspect ratio.
set -euo pipefail
build=$(realpath "${1:?Provide a configured Chrono build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(cd "$(dirname "$0")/../../.." && pwd)
compiler=${CXX:-$(setting CMAKE_CXX_COMPILER)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/metal-lens.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
shader="$root/src/chrono_sensor/metal/shaders/ChMetalRTShaderMSL.h"
{
    sed -n '/^struct Uniforms {/,/^};/p' "$shader"
    sed -n '/^static inline float3 camRayDir(/,/^}/p' "$shader"
    grep -E '^static inline (uint pcg|float rndf)\(' "$shader"
} > "$tmp/functions.inc"
sed -n '/^    if(u.apertureR>0.0 && u.mode!=6u){/,/^    }/p' "$shader" > "$tmp/lens.inc"
test "$(wc -l < "$tmp/lens.inc")" = 6
cat > "$tmp/main.cpp" <<'CPP'
#include <cmath>
#include <cstdio>
namespace metal {
typedef unsigned uint;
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
struct float4 {
    float x, y, z, w;
};
struct ray {
    float3 origin, direction;
};
inline float2 operator*(float2 a, float b) { return {a.x * b, a.y * b}; }
inline float2 operator*(float b, float2 a) { return a * b; }
inline float2 operator/(float2 a, float b) { return {a.x / b, a.y / b}; }
inline float length(float2 a) { return std::sqrt(a.x * a.x + a.y * a.y); }
inline float3 operator*(float3 a, float b) { return {a.x * b, a.y * b, a.z * b}; }
inline float3 operator*(float b, float3 a) { return a * b; }
inline float3 operator+(float3 a, float3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline float3 operator-(float3 a, float3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline float3& operator+=(float3& a, float3 b) { return a = a + b; }
inline float3 normalize(float3 a) { return a * (1.0f / std::sqrt(a.x * a.x + a.y * a.y + a.z * a.z)); }
inline float abs(float v) { return std::fabs(v); }
inline float sqrt(float v) { return std::sqrt(v); }
inline float sin(float v) { return std::sin(v); }
inline float cos(float v) { return std::cos(v); }
inline float tan(float v) { return std::tan(v); }
inline float atan(float v) { return std::atan(v); }
#define constant const
#define thread
#include "functions.inc"
inline ray lens(const Uniforms& u, float3 dir, uint& pseed) {
    ray r;
    r.origin = float3(u.camPos);
    r.direction = dir;
#include "lens.inc"
    return r;
}
}  // namespace metal
using namespace metal;
int main(int, char** argv) {
    FILE* out = fopen(argv[1], "w");
    auto put = [&](float3 v) { fprintf(out, "%.9g,%.9g,%.9g,", v.x, v.y, v.z); };
    uint seed = 20240229u;
    // Orthonormal camera bases: right, up, forward.
    const float3 bases[2][3] = {{{0, -1, 0}, {0, 0, 1}, {1, 0, 0}}, {{0.6f, 0.8f, 0}, {0.48f, -0.36f, 0.8f}, {-0.64f, 0.48f, 0.6f}}};
    for (int k = 0; k < 48; k++) {
        Uniforms u{};
        u.width = 64;
        u.height = 48;
        u.tanHalfFov = 0.5f;
        const float3* b = bases[k % 2];
        u.camRight = b[0];
        u.camUp = b[1];
        u.camForward = b[2];
        u.camPos = k % 2 ? float3(3, -2, 1.5f) : float3(0, 0, 0);
        u.apertureR = k % 6 == 5 ? 0.f : 0.01f * float(1 + k % 7);
        u.focalDist = 0.5f + 0.75f * float(k % 9);
        const float nx = (rndf(seed) * 2 - 1) * 64 / 48, ny = rndf(seed) * 2 - 1;
        const float3 dir = camRayDir(nx, ny, u);
        uint copy = seed;
        const float a = rndf(copy), c = rndf(copy);
        const ray r = lens(u, dir, seed);
        for (int i = 0; i < 3; i++) put(b[i]);
        put(u.camPos);
        fprintf(out, "%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,", u.apertureR, u.focalDist, nx, ny, a, c);
        put(dir);
        put(r.origin);
        fprintf(out, "%.9g,%.9g,%.9g\n", r.direction.x, r.direction.y, r.direction.z);
    }
    fclose(out);
}
CPP
"$compiler" -std=c++17 -O1 -ffp-contract=off -fsingle-precision-constant -I"$tmp" "$tmp/main.cpp" -o "$tmp/main"
"$tmp/main" "$out/metal-lens.csv"
