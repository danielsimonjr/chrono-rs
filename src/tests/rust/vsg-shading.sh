#!/usr/bin/env bash
# Usage: bash src/tests/rust/vsg-shading.sh BUILD OUT PHONG
# Compiles data/vsg/shaders/chronoPbrShader.frag with shadows_hard.glsl, and standard_phong.frag
# of VulkanSceneGraph, as C++ and evaluates their main functions for random inputs. PHONG is the
# path of data/shaders/standard_phong.frag in vsgExamples v1.1.10. The view matrix is the
# identity and the camera is at the origin.
# Headerless cpp.csv, 192 columns:
#   0 set (0 physical, 1 physical with maps, 2 specular-glossiness with maps, 3 the same without
#   maps, 4 Phong), 1 front face, 2 position, 5 normal, 8 vertex color, 12 base color factor,
#   16 emission, 20 diffuse factor, 24 specular factor (w: shininess), 28 ambient factor,
#   32 metallic, 33 roughness, 34 alpha cutoff, 35 zero,
#   texels: 36 base, 40 normal, 44 occlusion, 45 emission, 48 specular, 52 metallic-roughness,
#   derivatives: 55 and 58 position, 61 and 63 texture coordinates,
#   65 light data (30 vectors: counts, one ambient, two directional, one point and one spot light),
#   185 depth of the two shadow maps, 187 discarded, 188 output color.
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
phong=${3:?Provide standard_phong.frag of vsgExamples v1.1.10}
root=$(cd "$(dirname "$0")/../../.." && pwd)
compiler=$(sed -n "s/^CMAKE_CXX_COMPILER:[^=]*=//p" "$build/CMakeCache.txt")
# Declarations lose their GLSL qualifiers. A swizzle becomes a method.
translate() {
    tr -d '\r' < "$1" | sed \
        -e '/^#version/d' -e '/^#extension/d' -e '/^#pragma/d' \
        -e 's/^#include "shadows.glsl"/#include "shadows.inc"/' \
        -e 's/^layout([^)]*) *//' \
        -e 's/^uniform sampler2D /sampler2D /' -e 's/^uniform /struct /' -e 's/^in //' -e 's/^out //' \
        -e 's/const in /const /g' -e 's/inout vec3 /vec3\& /g' \
        -e 's/\.\(rgb\|xyz\|xy\|st\)\([^A-Za-z0-9_(]\|$\)/.\1()\2/g' \
        -e 's/\.\(rgb\|xyz\|xy\|st\)\([^A-Za-z0-9_(]\|$\)/.\1()\2/g' \
        -e 's/discard;/{ discarded = true; return; }/' -e 's/^void main()/void shade()/'
}
translate "$root/data/vsg/shaders/chronoPbrShader.frag" > "$out/pbr.inc"
translate "$root/data/vsg/shaders/shadows_hard.glsl" > "$out/shadows.inc"
translate "$phong" > "$out/phong.inc"
cat > "$out/shading.cpp" <<'CPP'
#include <cmath>
#include <cstdio>
#include <random>
#include <vector>

namespace glsl {
struct vec2 {
    union { struct { float x, y; }; struct { float s, t; }; };
    vec2(float a = 0) : x(a), y(a) {}
    vec2(float a, float b) : x(a), y(b) {}
    vec2 st() const { return *this; }
    vec2 xy() const { return *this; }
};
struct vec3 {
    union { struct { float x, y, z; }; struct { float r, g, b; }; };
    vec3(float a = 0) : x(a), y(a), z(a) {}
    vec3(float a, float b, float c) : x(a), y(b), z(c) {}
    vec3& rgb() { return *this; }
    vec3 rgb() const { return *this; }
    vec3 xyz() const { return *this; }
};
struct vec4 {
    union { struct { float x, y, z, w; }; struct { float r, g, b, a; }; };
    vec4(float v = 0) : x(v), y(v), z(v), w(v) {}
    vec4(float p, float q, float u, float v) : x(p), y(q), z(u), w(v) {}
    vec4(vec3 p, float v) : x(p.x), y(p.y), z(p.z), w(v) {}
    vec4(vec2 p, float u, float v) : x(p.x), y(p.y), z(u), w(v) {}
    vec3& rgb() { return reinterpret_cast<vec3&>(*this); }
    vec3 rgb() const { return vec3(x, y, z); }
    vec3 xyz() const { return vec3(x, y, z); }
    vec2 st() const { return vec2(x, y); }
    float operator[](int i) const { return (&x)[i]; }
};
#define EACH(V, OP, ...) \
    inline V operator OP(const V& a, const V& b) { return __VA_ARGS__; } \
    inline V& operator OP##=(V& a, const V& b) { return a = a OP b; }
#define ALL(OP) \
    EACH(vec2, OP, vec2(a.x OP b.x, a.y OP b.y)) \
    EACH(vec3, OP, vec3(a.x OP b.x, a.y OP b.y, a.z OP b.z)) \
    EACH(vec4, OP, vec4(a.x OP b.x, a.y OP b.y, a.z OP b.z, a.w OP b.w))
ALL(+) ALL(-) ALL(*) ALL(/)
inline vec3 operator-(const vec3& a) { return vec3(-a.x, -a.y, -a.z); }
struct mat3 {
    vec3 c[3];
    mat3(vec3 a, vec3 b, vec3 d) : c{a, b, d} {}
    vec3 operator*(vec3 v) const { return c[0] * v.x + c[1] * v.y + c[2] * v.z; }
};
struct mat4 {
    vec4 c[4];
    mat4(vec4 a, vec4 b, vec4 d, vec4 e) : c{a, b, d, e} {}
    vec4 operator*(vec4 v) const { return c[0] * v.x + c[1] * v.y + c[2] * v.z + c[3] * v.w; }
};
inline float sqrt(float a) { return std::sqrt(a); }
inline float abs(float a) { return std::abs(a); }
inline float radians(float a) { return a * 0.017453292519943295f; }
inline float exp2(float a) { return std::exp2(a); }
inline float pow(float a, float b) { return std::pow(a, b); }
inline float min(float a, float b) { return b < a ? b : a; }
inline float max(float a, float b) { return a < b ? b : a; }
inline float clamp(float v, float a, float b) { return min(max(v, a), b); }
inline float mix(float a, float b, float t) { return a * (1.0f - t) + b * t; }
inline vec3 mix(vec3 a, vec3 b, float t) { return a * (1.0f - t) + b * t; }
inline float smoothstep(float a, float b, float v) {
    float t = clamp((v - a) / (b - a), 0.0f, 1.0f);
    return t * t * (3.0f - 2.0f * t);
}
inline float dot(vec3 a, vec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline vec3 cross(vec3 a, vec3 b) {
    return vec3(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x);
}
inline vec3 normalize(vec3 a) { return a / sqrt(dot(a, a)); }
inline vec3 reflect(vec3 i, vec3 n) { return i - n * (2.0f * dot(n, i)); }

// Each texture is constant. Derivatives and shadow maps are inputs.
struct sampler2D { vec4 texel; };
inline vec4 texture(const sampler2D& s, vec2) { return s.texel; }
float shadow_depth[2];
struct sampler2DArrayShadow { sampler2DArrayShadow(int, int) {} };
const int shadowMaps = 0, shadowMapShadowSampler = 0;
inline vec4 texture(const sampler2DArrayShadow&, vec4 c) { return vec4(c.w > shadow_depth[int(c.z)] ? 1.0f : 0.0f); }
vec3 dx3, dy3;
vec2 dx2, dy2;
inline vec3 dFdx(vec3) { return dx3; }
inline vec3 dFdy(vec3) { return dy3; }
inline vec2 dFdx(vec2) { return dx2; }
inline vec2 dFdy(vec2) { return dy2; }
bool gl_FrontFacing, discarded;

#define calculateShadowCoverageForDirectionalLight(light, map, T, B, color) \
    calculateShadowCoverageForDirectionalLightHard(light, map, color)
#define calculateShadowCoverageForSpotLight(light, map, T, B, dist, color) \
    calculateShadowCoverageForSpotLightHard(light, map, color)
#define VSG_TWO_SIDED_LIGHTING
#define VSG_ALPHA_TEST
namespace physical {
#include "pbr.inc"
}
#define VSG_DIFFUSE_MAP
#define VSG_NORMAL_MAP
#define VSG_LIGHTMAP_MAP
#define VSG_EMISSIVE_MAP
#define VSG_METALLROUGHNESS_MAP
namespace physical_maps {
#include "pbr.inc"
}
#undef VSG_METALLROUGHNESS_MAP
#define VSG_SPECULAR_MAP
namespace phong {
#include "phong.inc"
}
#define VSG_WORKFLOW_SPECGLOSS
namespace glossy_maps {
#include "pbr.inc"
}
#undef VSG_DIFFUSE_MAP
#undef VSG_NORMAL_MAP
#undef VSG_LIGHTMAP_MAP
#undef VSG_EMISSIVE_MAP
#undef VSG_SPECULAR_MAP
namespace glossy {
#include "pbr.inc"
}
}  // namespace glsl
using namespace glsl;

std::mt19937 generator(7);
float U(float a, float b) { return a + (b - a) * (float)(generator() / 4294967296.0); }
vec3 V(float a, float b) { float x = U(a, b), y = U(a, b), z = U(a, b); return vec3(x, y, z); }
vec4 C() { vec3 c = V(0, 1); return vec4(c, U(0.2f, 1)); }
vec3 Unit() {
    for (;;) {
        vec3 v = V(-1, 1);
        float n = dot(v, v);
        if (n > 0.01f && n < 1) return normalize(v);
    }
}
struct Input {
    float front;
    vec3 p, n;
    vec4 color, base, emissive, diffuse, specular, ambient;
    float metallic, roughness, cutoff;
    vec4 base_map, normal_map;
    float occlusion;
    vec3 emissive_map;
    vec4 specular_map;
    vec3 mr;
    vec3 q1, q2;
    vec2 st1, st2;
    vec4 light[30];
    float depth[2];
};

#define VARYINGS(N) \
    N::eyePos = i.p; N::viewDir = -i.p; N::normalDir = i.n; N::vertexColor = i.color; \
    N::texCoord[0] = vec2(0.5f, 0.5f); N::texCoordIndices = {}; \
    for (int k = 0; k < 30; k++) N::lightData.values[k] = i.light[k];
#define PBR(N) \
    VARYINGS(N) \
    N::pbr = {i.base, i.emissive, i.diffuse, i.specular, i.metallic, i.roughness, 1.0f, i.cutoff}; \
    N::shade(); \
    result = N::outColor;

int main() {
    for (int set = 0; set < 5; set++) {
        for (int row = 0; row < 40; row++) {
            Input i;
            i.front = row % 3 != 0;
            i.p = vec3(U(-2, 2), U(-2, 2), U(-6, -2));
            i.n = Unit() * U(0.5f, 2);
            i.color = C(); i.base = C(); i.emissive = vec4(V(0, 0.2f), set == 4 ? 1.0f : U(0, 1));
            i.diffuse = C(); i.specular = vec4(V(0, 1), U(1, 100)); i.ambient = C();
            i.metallic = row % 4 == 0 ? 0.0f : U(0, 1); i.roughness = U(0.05f, 1); i.cutoff = U(0, 0.1f);
            i.base_map = C(); i.normal_map = vec4(U(0.3f, 0.7f), U(0.3f, 0.7f), U(0.8f, 1), 1);
            i.occlusion = U(0, 1); i.emissive_map = V(0, 1); i.specular_map = C(); i.mr = V(0, 1);
            i.q1 = V(-1, 1); i.q2 = V(-1, 1); i.st1 = vec2(U(-1, 1), U(-1, 1)); i.st2 = vec2(U(-1, 1), U(-1, 1));
            int k = 0;
            auto put = [&](vec4 v) { i.light[k++] = v; };
            put(vec4(1, 2, 1, 1));
            put(vec4(V(0, 1), U(0, 0.5f)));
            put(vec4(V(0, 1), U(0, 2))); put(vec4(Unit(), 0)); put(vec4(0.0f));
            // Two shadow maps. The first covers a part of the positions.
            put(vec4(V(0, 1), row % 5 == 0 ? 0.0005f : U(0, 2))); put(vec4(Unit(), 0)); put(vec4(2, 0, 0, 0));
            for (float scale : {0.35f, 0.1f}) {
                put(vec4(scale, 0, 0, 0)); put(vec4(0, scale, 0, 0)); put(vec4(0, 0, scale, 0));
                put(vec4(0.5f, 0.5f, 0.5f + 4 * scale, 1));
                put(vec4(0.0f)); put(vec4(0.0f)); put(vec4(0.0f)); put(vec4(0.0f));
            }
            for (float& d : i.depth) d = U(0.2f, 0.8f);
            put(vec4(V(0, 1), U(5, 40))); put(vec4(V(-4, 4), 0));
            vec3 spot = V(-3, 3);
            float inner = U(0.05f, 0.3f), outer = inner + U(0.05f, 0.5f);
            put(vec4(V(0, 1), U(5, 40))); put(vec4(spot, std::cos(inner)));
            // The cone points near the surface point.
            put(vec4(normalize(i.p + V(-1, 1) - spot), std::cos(outer))); put(vec4(0.0f));
            if (k > 30) return 1;
            while (k < 30) put(vec4(0.0f));

            gl_FrontFacing = i.front != 0; discarded = false;
            dx3 = i.q1; dy3 = i.q2; dx2 = i.st1; dy2 = i.st2;
            shadow_depth[0] = i.depth[0]; shadow_depth[1] = i.depth[1];
            vec4 ao(i.occlusion), glow(i.emissive_map, 1), mr(i.mr, 1), result;
            if (set == 0) { PBR(physical) }
            if (set == 1) {
                physical_maps::diffuseMap = {i.base_map}; physical_maps::normalMap = {i.normal_map};
                physical_maps::aoMap = {ao}; physical_maps::emissiveMap = {glow}; physical_maps::mrMap = {mr};
                PBR(physical_maps)
            }
            if (set == 2) {
                glossy_maps::diffuseMap = {i.base_map}; glossy_maps::normalMap = {i.normal_map};
                glossy_maps::aoMap = {ao}; glossy_maps::emissiveMap = {glow}; glossy_maps::specularMap = {i.specular_map};
                PBR(glossy_maps)
            }
            if (set == 3) { PBR(glossy) }
            if (set == 4) {
                phong::diffuseMap = {i.base_map}; phong::normalMap = {i.normal_map};
                phong::aoMap = {ao}; phong::emissiveMap = {glow}; phong::specularMap = {i.specular_map};
                VARYINGS(phong)
                phong::material.ambientColor = i.ambient; phong::material.diffuseColor = i.base;
                phong::material.specularColor = i.specular; phong::material.emissiveColor = i.emissive;
                phong::material.shininess = i.specular.w;
                phong::material.alphaMask = 1; phong::material.alphaMaskCutoff = i.cutoff;
                phong::shade();
                result = phong::outColor;
            }
            if (discarded) result = vec4(0.0f);
            std::vector<float> f{(float)set, i.front};
            auto add3 = [&](vec3 v) { f.insert(f.end(), {v.x, v.y, v.z}); };
            auto add4 = [&](vec4 v) { f.insert(f.end(), {v.x, v.y, v.z, v.w}); };
            add3(i.p); add3(i.n); add4(i.color); add4(i.base); add4(i.emissive); add4(i.diffuse); add4(i.specular); add4(i.ambient);
            f.insert(f.end(), {i.metallic, i.roughness, i.cutoff, 0.0f});
            add4(i.base_map); add4(i.normal_map); f.push_back(i.occlusion); add3(i.emissive_map); add4(i.specular_map); add3(i.mr);
            add3(i.q1); add3(i.q2); f.insert(f.end(), {i.st1.x, i.st1.y, i.st2.x, i.st2.y});
            for (vec4 v : i.light) add4(v);
            f.insert(f.end(), {i.depth[0], i.depth[1], (float)discarded});
            add4(result);
            for (size_t c = 0; c < f.size(); c++) std::printf(c ? ",%.9g" : "%.9g", f[c]);
            std::printf("\n");
        }
    }
}
CPP
"${CXX:-$compiler}" -std=gnu++20 -O1 -fno-strict-aliasing -fsingle-precision-constant -w -I"$out" "$out/shading.cpp" -o "$out/probe"
"$out/probe" > "$out/cpp.csv"
 