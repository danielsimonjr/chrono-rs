// Host stand-ins for the CUDA and OptiX headers that the ray tracing shaders include.
// The shaders of src/chrono_sensor/optix/shaders compile unchanged against this folder.
// The vector types have the CUDA names, sizes and constructor functions.
#pragma once
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <type_traits>

#define __device__
#define __host__
#define __global__
#define __constant__ inline

#define HOST_VECTORS(T, S)                                                  \
    struct T##2 { S x, y; };                                                \
    struct T##3 { S x, y, z; };                                             \
    struct alignas(4 * sizeof(S)) T##4 { S x, y, z, w; };                   \
    inline T##2 make_##T##2(S x, S y) { return {x, y}; }                    \
    inline T##3 make_##T##3(S x, S y, S z) { return {x, y, z}; }            \
    inline T##4 make_##T##4(S x, S y, S z, S w) { return {x, y, z, w}; }
HOST_VECTORS(float, float)
HOST_VECTORS(int, int)
HOST_VECTORS(uint, unsigned int)
HOST_VECTORS(uchar, unsigned char)
HOST_VECTORS(ushort, unsigned short)
#undef HOST_VECTORS
