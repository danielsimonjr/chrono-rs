// The generator is not the one of cuRAND. It is the 32-bit PCG of rust/src/rays, so that the shaders, the Rust code
// and the WGSL code draw the same numbers. The range (0, 1] is the one of curand_uniform.
#pragma once
#include "vector_types.h"
struct curandState_t { uint32_t state; };
inline float curand_uniform(curandState_t* s) {
    s->state = s->state * 747796405u + 2891336453u;
    uint32_t x = ((s->state >> ((s->state >> 28) + 4)) ^ s->state) * 277803737u;
    x = (x >> 22) ^ x;
    return float((x >> 8) + 1) * 5.9604644775390625e-8f;
}
// Two numbers for two arguments of one call. The first caller draws both, in the order of the arguments.
inline float host_draw(curandState_t* s, int argument) {
    static float values[2];
    static bool drawn = false;
    if (!drawn) { values[0] = curand_uniform(s); values[1] = curand_uniform(s); }
    drawn = !drawn;
    return values[argument];
}
