// Scalar functions and textures of the CUDA runtime.
#pragma once
#include "vector_types.h"
typedef unsigned long long cudaTextureObject_t;
template <class A, class B> constexpr std::common_type_t<A, B> max(A a, B b) {
    using T = std::common_type_t<A, B>;
    return T(a) < T(b) ? T(b) : T(a);
}
template <class A, class B> constexpr std::common_type_t<A, B> min(A a, B b) {
    using T = std::common_type_t<A, B>;
    return T(b) < T(a) ? T(b) : T(a);
}
inline float __saturatef(float x) { return x > 0.f ? (x < 1.f ? x : 1.f) : 0.f; }
inline float __int_as_float(int i) { float f; memcpy(&f, &i, 4); return f; }
inline int __float_as_int(float f) { int i; memcpy(&i, &f, 4); return i; }

// A texture with normalized coordinates, wrapped addressing and texels in row-major order. The filter weights have
// the full float precision. The hardware rounds them to 8 fractional bits.
struct HostTexture {
    int width, height, channels;
    bool linear;
    const float* texels;
};
inline float4 host_texel(const HostTexture& t, int i, int j) {
    i = ((i % t.width) + t.width) % t.width;
    j = ((j % t.height) + t.height) % t.height;
    const float* p = t.texels + size_t(t.channels) * (size_t(j) * t.width + i);
    return {p[0], t.channels > 1 ? p[1] : 0.f, t.channels > 2 ? p[2] : 0.f, t.channels > 3 ? p[3] : 0.f};
}
inline float4 host_fetch(cudaTextureObject_t object, float u, float v) {
    const HostTexture& t = *reinterpret_cast<const HostTexture*>(object);
    float x = (u - floorf(u)) * t.width, y = (v - floorf(v)) * t.height;
    if (!t.linear) return host_texel(t, int(floorf(x)), int(floorf(y)));
    x -= .5f; y -= .5f;
    float i = floorf(x), j = floorf(y), a = x - i, b = y - j;
    float4 p = host_texel(t, int(i), int(j)), q = host_texel(t, int(i) + 1, int(j));
    float4 r = host_texel(t, int(i), int(j) + 1), s = host_texel(t, int(i) + 1, int(j) + 1);
    auto mix = [&](float p, float q, float r, float s) {
        return (1 - b) * ((1 - a) * p + a * q) + b * ((1 - a) * r + a * s);
    };
    return {mix(p.x, q.x, r.x, s.x), mix(p.y, q.y, r.y, s.y), mix(p.z, q.z, r.z, s.z), mix(p.w, q.w, r.w, s.w)};
}
template <class T> T tex2D(cudaTextureObject_t object, float u, float v);
template <> inline float4 tex2D<float4>(cudaTextureObject_t object, float u, float v) { return host_fetch(object, u, v); }
template <> inline float tex2D<float>(cudaTextureObject_t object, float u, float v) { return host_fetch(object, u, v).x; }
