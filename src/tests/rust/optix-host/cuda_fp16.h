// IEEE binary16 with rounding to nearest even, as the CUDA conversions do.
#pragma once
#include "vector_types.h"
#ifdef HOST_FULL_HALF  // keep all digits, for tables that check a renderer in higher precision
struct __half { float value; };
inline float __half2float(__half h) { return h.value; }
inline __half __float2half(float f) { return {f}; }
#else
struct __half { uint16_t bits; };
inline float __half2float(__half h) {
    unsigned e = h.bits >> 10 & 31, m = h.bits & 1023;
    float v = e == 0 ? ldexpf(float(m), -24) : e == 31 ? (m ? NAN : INFINITY) : ldexpf(float(m + 1024), int(e) - 25);
    return h.bits >> 15 ? -v : v;
}
inline __half __float2half(float f) {
    uint16_t sign = signbit(f) ? 0x8000 : 0;
    float a = fabsf(f);
    if (isnan(a)) return {uint16_t(sign | 0x7e00)};
    if (a >= 65520.f) return {uint16_t(sign | 0x7c00)};
    if (a < 6.103515625e-05f) return {uint16_t(sign | uint16_t(nearbyintf(ldexpf(a, 24))))};
    int e;
    unsigned m = unsigned(nearbyintf(ldexpf(frexpf(a, &e), 11)));
    return {uint16_t(sign | (((e + 14) << 10) + (m - 1024)))};
}
#endif
