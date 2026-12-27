#!/usr/bin/env bash
# Usage: bash src/tests/rust/sensor-cuda.sh BUILD OUT (shared Chrono_core)
# The CUDA filters of the lidar, the radar and the camera on the host. The .cu files of src/chrono_sensor/cuda compile
# whole: a launch `kernel<<<blocks, threads>>>(...)` becomes a loop over the threads in index order, optix-host supplies
# the types, and curand_normal draws the portable normal numbers of rust/src/noise.rs from one stream.
# Headerless rows of OUT/cpp.csv: op,width,height,a,b,c,d,e,seed,inputs,input...,output...
#   0 grayscale (RGBA8)        1 lidar clip (a threshold, b default range)
#   2 mean, 3 strongest, 4 first, 5 dual reduction of width by height rays (a radius)
#   6 point cloud, 7 point cloud of a dual scan (a horizontal field of view, b highest, c lowest elevation)
#   8 radar points (a, b fields of view)
#   9 lidar noise (a range, b vertical, c horizontal, d intensity deviation)
#   10 camera noise (a mean, b deviation), 11 pixel dependent (a slope, b intercept)
#   12 RGBA8 to RGB floats, 13 bytes to tensor, 14 tensor to bytes, 15 and 16 the same in CHW order (4 channels),
#   17 normalize (a add, b factor)
#   18 blur in place (a factor), 19 RGBA8 average, 20 float average (a factor, b channels), 21 RGBA16 average (a, b),
#   22 floats to RGBA8, 23 exposure correction (a, b, c, d = a, a1, b, b1),
#   24 R8 average (a factor)
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=${CXX:-$(setting CMAKE_CXX_COMPILER)}
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
host=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/optix-host
tmp=$(mktemp -d "${TMPDIR:-/tmp}/sensor-cuda.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
mkdir -p "$tmp/thrust"
# The half floats of image_ops.cu keep the f32 value: sensor-image-ops.sh compares their conversions.
printf '#pragma once\nusing __half = float;\ninline float __half2float(__half v) { return v; }\ninline __half __float2half(float v) { return v; }\n' \
    > "$tmp/cuda_fp16.h"
cat > "$tmp/cuda.h" <<'CPP'
#pragma once
#include <cmath>
#include <math.h>
#include "cuda_runtime_api.h"
#include "cuda_fp16.h"
typedef struct CUstream_st* CUstream;
struct HostIndex { unsigned int x; };
inline HostIndex blockDim, blockIdx, threadIdx;
template <class F> void host_launch(int blocks, int threads, F kernel) {
    blockDim.x = threads;
    for (blockIdx.x = 0; blockIdx.x < unsigned(blocks); blockIdx.x++)
        for (threadIdx.x = 0; threadIdx.x < unsigned(threads); threadIdx.x++) kernel();
}
template <class F> void host_launch(int blocks, int threads, int, CUstream, F kernel) { host_launch(blocks, threads, kernel); }
enum { cudaMemcpyHostToDevice };
template <class T> void cudaMalloc(T** p, size_t bytes) { *p = (T*)malloc(bytes); }
inline void cudaMalloc(void** p, size_t bytes) { *p = malloc(bytes); }
inline void cudaMemcpy(void* to, const void* from, size_t bytes, int) { memcpy(to, from, bytes); }
inline void cudaMemset(void* p, int value, size_t bytes) { memset(p, value, bytes); }
inline void cudaFree(void* p) { free(p); }
template <class T> T atomicAdd(T* p, T v) { T old = *p; *p += v; return old; }
CPP
printf '#pragma once\n' > "$tmp/curand.h"
cat > "$tmp/curand_kernel.h" <<'CPP'
#pragma once
#include "cuda.h"
struct curandState_t { unsigned int index; };
inline uint32_t host_seed;
inline void curand_init(unsigned long long seed, unsigned long long index, unsigned long long, curandState_t* s) {
    if (index == 0) host_seed = uint32_t(seed);
    s->index = unsigned(index);
}
inline double host_uniform() {
    uint32_t s = host_seed % 2147483647u;
    host_seed = uint32_t(uint64_t(s ? s : 1) * 48271u % 2147483647u);
    return host_seed / 2147483647.;
}
inline float curand_normal(curandState_t*) {
    double u = host_uniform(), v = host_uniform();
    return float(std::sqrt(-2. * std::log(u)) * std::cos(6.283185307179586 * v));
}
float curand_uniform(curandState_t*);
CPP
cat > "$tmp/thrust/device_vector.h" <<'CPP'
#pragma once
#include <algorithm>
#include <utility>
#include <vector>
#include "cuda.h"
namespace thrust {
template <class T> using device_vector = std::vector<T>;
template <class T> using device_ptr = T*;
template <class T> T* device_pointer_cast(T* p) { return p; }
template <class A, class B> using pair = std::pair<A, B>;
template <class I> std::pair<I, I> minmax_element(I a, I b) { return std::minmax_element(a, b); }
}  // namespace thrust
CPP
for f in extrema pair execution_policy; do printf '#include "device_vector.h"\n' > "$tmp/thrust/$f.h"; done
files=(grayscale lidar_clip lidar_reduce lidar_noise pointcloud radarprocess camera_noise nn_prep image_ops curand_utils)
flags=(-std=c++17 -O1 -w -fno-strict-aliasing -ffp-contract=off -I"$tmp" -I"$host" -I"$root/src" -I"$build" -isystem "$eigen")
objects=()
for f in "${files[@]}"; do
    launches=$(grep -c '^ *[a-zA-Z0-9_]*<<<' "$root/src/chrono_sensor/cuda/$f.cu")
    perl -0pe 's/^( *)(\w+)<<<(.*?)>>>\s*(\(.*?\));/$1host_launch($3, [&] { $2$4; });/gms' \
        "$root/src/chrono_sensor/cuda/$f.cu" > "$tmp/$f.cpp"
    [ "$(grep -c '^ *host_launch(' "$tmp/$f.cpp")" = "$launches" ]
    "$compiler" "${flags[@]}" -I"$root/src/chrono_sensor/cuda" -c "$tmp/$f.cpp" -o "$tmp/$f.o" &
    objects+=("$tmp/$f.o")
done
cat > "$tmp/main.cpp" <<'CPP'
#include <cstdio>
#include <random>
#include <vector>
#include "cuda.h"
#include "curand_kernel.h"
#include "chrono_sensor/cuda/grayscale.cuh"
#include "chrono_sensor/cuda/lidar_clip.cuh"
#include "chrono_sensor/cuda/lidar_reduce.cuh"
#include "chrono_sensor/cuda/lidar_noise.cuh"
#include "chrono_sensor/cuda/pointcloud.cuh"
#include "chrono_sensor/cuda/radarprocess.cuh"
#include "chrono_sensor/cuda/camera_noise.cuh"
#include "chrono_sensor/cuda/nn_prep.cuh"
#include "chrono_sensor/cuda/image_ops.cuh"
#include "chrono_sensor/cuda/curand_utils.cuh"
using namespace chrono::sensor;
using Bytes = std::vector<unsigned char>;
using Floats = std::vector<float>;
using Shorts = std::vector<unsigned short>;
static std::minstd_rand engine(7);
static float unit() { return std::uniform_real_distribution<float>(0.f, 1.f)(engine); }
template <class A, class B>
static void row(int op, int w, int h, std::vector<float> p, unsigned seed, const A& in, const B& out) {
    p.resize(5);
    std::printf("%d,%d,%d", op, w, h);
    for (float v : p) std::printf(",%.9g", v);
    std::printf(",%u,%zu", seed, in.size());
    for (auto v : in) std::printf(",%.9g", double(v));
    for (auto v : out) std::printf(",%.9g", double(v));
    std::puts("");
}
static Bytes image(int n) {
    Bytes b(n);
    for (auto& v : b) v = (unsigned char)(engine() >> 7);
    if (n >= 8) b[0] = 0, b[5] = 255;
    return b;
}
int main() {
    CUstream s = nullptr;
    // Images. The widths and heights exceed the largest radius of a blur, 3, which the kernels need.
    const int sizes[][2] = {{4, 4}, {12, 6}, {6, 12}, {30, 24}};
    for (auto& z : sizes) {
        const int w = z[0], h = z[1], N = w * h;
        const Bytes in = image(4 * N);
        { Bytes o(N); cuda_grayscale((void*)in.data(), o.data(), w, h, s); row(0, w, h, {}, 0, in, o); }
        if (N < 100) {
            { Floats o(3 * N); preprocess_RGBA8_to_FLOAT3((void*)in.data(), o.data(), h, w); row(12, w, h, {}, 0, in, o); }
            Floats t(4 * N), c(4 * N);
            preprocess_RGBA8_to_FLOAT4((void*)in.data(), t.data(), 4 * N); row(13, w, h, {}, 0, in, t);
            preprocess_RGBA8_to_FLOAT4_CHW((void*)in.data(), c.data(), 4, h, w); row(15, w, h, {}, 0, in, c);
            Floats f(4 * N);
            for (auto& v : f) v = 2 * unit() - 1;
            f[0] = -1; f[1] = 1;
            { Bytes o(4 * N); postprocess_FLOAT4_to_RGBA8(f.data(), o.data(), 4 * N); row(14, w, h, {}, 0, f, o); }
            { Bytes o(4 * N); postprocess_FLOAT4_to_RGBA8_CHW(f.data(), o.data(), 4, h, w); row(16, w, h, {}, 0, f, o); }
            { Floats o = f; preprocess_normalize_float(o.data(), .3f, 1.7f, 4, h, w); row(17, w, h, {.3f, 1.7f}, 0, f, o); }
            for (int channels : {1, 3, 4}) for (int factor : {1, 2}) {
                Floats i(f.begin(), f.begin() + channels * N), o(channels * N / factor / factor);
                cuda_image_alias_float(i.data(), o.data(), w / factor, h / factor, factor, channels, s);
                row(20, w, h, {float(factor), float(channels)}, 0, i, o);
                Shorts a(channels * N), b(o.size());
                for (auto& v : a) v = (unsigned short)(engine() >> 9);
                a[0] = 65535;
                cuda_image_alias_rgba16(a.data(), b.data(), w / factor, h / factor, factor, channels, s);
                row(21, w, h, {float(factor), float(channels)}, 0, a, b);
            }
            for (auto& v : f) v = 1.4f * unit() - .2f;
            { Bytes o(4 * N); cuda_image_float4_to_uchar4(f.data(), o.data(), w, h, s); row(22, w, h, {}, 0, f, o); }
            for (int factor : {1, 2, 3, 5}) {
                if (int(3.14f * factor / 4.f) >= std::min(w, h)) continue;
                Bytes o = in; cuda_image_gauss_blur_char(o.data(), w, h, 4, factor, s);
                row(18, w, h, {float(factor)}, 0, in, o);
            }
            for (int factor : {1, 2}) {
                Bytes o(4 * N / factor / factor);
                cuda_image_alias((void*)in.data(), o.data(), w / factor, h / factor, factor, 4, s);
                row(19, w, h, {float(factor)}, 0, in, o);
                const Bytes gray(in.begin(), in.begin() + N);  // the R8 buffer of ChFilterImageResize
                Bytes g(N / factor / factor);
                cuda_image_alias((void*)gray.data(), g.data(), w / factor, h / factor, factor, 1, s);
                row(24, w, h, {float(factor)}, 0, gray, g);
            }
        }
        std::vector<curandState_t> rng(N);
        for (unsigned seed : {0u, 1234u, 4000000000u}) {
            Bytes o = in;
            init_cuda_rng(seed, rng.data(), N);
            cuda_camera_noise_const_normal(o.data(), w, h, .05f, .1f, rng.data(), s);
            row(10, w, h, {.05f, .1f}, seed, in, o);
            o = in;
            init_cuda_rng(seed, rng.data(), N);
            cuda_camera_noise_pixel_dependent(o.data(), w, h, .03f, .002f, rng.data(), s);
            row(11, w, h, {.03f, .002f}, seed, in, o);
        }
        // The exposure of a black or a white channel is infinite: the image keeps the range 1 to 254.
        Bytes e = in;
        for (auto& v : e) v = (unsigned char)(1 + v * 253 / 255);
        Bytes o = e;
        cuda_camera_exposure_correct(o.data(), w, h, .9f, .05f, .3f, -.2f, s);
        row(23, w, h, {.9f, .05f, .3f, -.2f}, 0, e, o);
    }
    // Lidar and radar scans. A miss has no range and no intensity. The ranges of one beam lie within centimetres, on both
    // sides of the kernel radius of 5 cm.
    for (int radius : {1, 2, 3}) for (auto& z : {std::pair<int, int>{1, 1}, {1, 4}, {5, 1}, {4, 3}, {30, 20}}) {
        const int d = 2 * radius - 1, w = z.first * d, h = z.second * d, N = w * h;
        if (N > 1000 && radius > 1) continue;
        Floats di(2 * N);
        for (int i = 0; i < N; i++) {
            const int beam = (i / w / d) * z.first + i % w / d;
            const bool miss = unit() < .25f || (beam == 1 && radius > 1);
            di[2 * i] = miss ? 0.f : 4.f + beam + .02f * int(8 * unit());
            di[2 * i + 1] = miss ? 0.f : unit() < .2f ? 5e-7f : .1f + .9f * unit();
        }
        Floats o(2 * z.first * z.second), dual(2 * o.size());
        if (N < 1000) {
            cuda_lidar_mean_reduce(di.data(), o.data(), w, h, radius, s); row(2, w, h, {float(radius)}, 0, di, o);
            cuda_lidar_strong_reduce(di.data(), o.data(), w, h, radius, s); row(3, w, h, {float(radius)}, 0, di, o);
            cuda_lidar_first_reduce(di.data(), o.data(), w, h, radius, s); row(4, w, h, {float(radius)}, 0, di, o);
            cuda_lidar_dual_reduce(di.data(), dual.data(), w, h, radius, s); row(5, w, h, {float(radius)}, 0, di, dual);
        }
        if (radius == 3) continue;
        Floats c = di;
        const float limit = di[1];  // the intensity of the first ray stays: it is not below the limit
        cuda_lidar_clip(c.data(), w, h, limit, 7.5f, s);
        row(1, w, h, {limit, 7.5f}, 0, di, c);
        Floats p(4 * N);
        cuda_pointcloud_from_depth(di.data(), p.data(), w, h, 2.1f, .3f, -.5f, s);
        row(6, w, h, {2.1f, .3f, -.5f}, 0, di, p);
        if (h % 2 == 0) {
            cuda_pointcloud_from_depth_dual_return(di.data(), p.data(), w, h / 2, 6.2f, .3f, -.5f, s);
            row(7, w, h / 2, {6.2f, .3f, -.5f}, 0, di, p);
            cuda_pointcloud_from_depth(di.data(), p.data(), w, h, 6.2f, .3f, -.5f, s);
        }
        std::vector<curandState_t> rng(N);
        for (float scale : {0.f, 1.f, 40.f}) {
            Floats n = p;
            n[0] *= 1e-8f; n[1] *= 1e-8f; n[2] *= 1e-8f;  // a range below the limit of the kernel
            // A range of a tenth of a millimetre, where the micrometre that the kernel adds to it changes the angles.
            if (N > 1) n[4] = 6e-5f, n[5] = -5e-5f, n[6] = 7e-5f, n[7] = .5f;
            const Floats before = n;
            init_cuda_rng(99, rng.data(), N);
            cuda_lidar_noise_normal(n.data(), w, h, .02f * scale, .001f * scale, .002f * scale, .01f * scale, rng.data(), s);
            row(9, w, h, {.02f * scale, .001f * scale, .002f * scale, .01f * scale}, 99, before, n);
        }
        Floats radar(8 * N), xyz(8 * N);
        for (int i = 0; i < N; i++) {
            radar[8 * i] = di[2 * i];
            radar[8 * i + 1] = 6.f * unit() - 3.f;
            radar[8 * i + 2] = unit() - .5f;
            for (int k = 3; k < 6; k++) radar[8 * i + k] = 20.f * unit() - 10.f;
            radar[8 * i + 6] = di[2 * i + 1];
            radar[8 * i + 7] = float(i % 5);
        }
        cuda_radar_pointcloud_from_angles(radar.data(), xyz.data(), w, h, 1.5f, .4f, s);
        row(8, w, h, {1.5f, .4f}, 0, radar, xyz);
    }
}
CPP
"$compiler" "${flags[@]}" -c "$tmp/main.cpp" -o "$tmp/main.o" &
for job in $(jobs -p); do wait "$job"; done
"$compiler" "$tmp/main.o" "${objects[@]}" -o "$tmp/main"
"$tmp/main" > "$out/cpp.csv"
