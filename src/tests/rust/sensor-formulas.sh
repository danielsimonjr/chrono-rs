#!/usr/bin/env bash
# The sensor filters that have one formula for CUDA and another one for the other back-ends of chrono_sensor.
# Compiles the Apply functions of both branches and the CUDA kernels for the host. Both take the random numbers of
# std::minstd_rand with the Box-Muller method, so that a port can reproduce each draw.
# Numeric rows: kind, then
#   0,width,height,radius,(range,intensity)...           samples of lidar beams
#   1,formulas,mode,(range,intensity)...                 their reduction
#   2,seed,sigma range,horizontal,vertical,intensity,(x,y,z,intensity)...    points
#   3,formulas,(x,y,z,intensity)...                      the points with noise
#   4,seed,(r,g,b,a)...                                  an image
#   5,formulas,model,a,b,(r,g,b,a)...                    the image with noise: constant (mean, sigma), pixel (slope, intercept)
#   6,formulas,gray...                                   the image in gray
#   7,seed,width,height,(r,g,b,distance)...              an image of the physics-based camera
#   8,filter,parameters (10),(r,g,b,a)...                its image after one filter: 0 defocus, 1 vignette, 2 exposure,
#                                                        3 noise, 4 gamma, 5 sigmoid and 6 linear response
#   9,a0,a1,a2,b0,b1,b2,time,a,b,(r,g,b,a)...           an RGBA8 image before and after ChFilterCameraExposureCorrect
#   10,(r,g,b,a)...                                      the image after the filter
# formulas: 0 CUDA, 1 the other back-ends. mode: LidarReturnMode.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=${CXX:-$(setting CMAKE_CXX_COMPILER)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/sensor-formulas.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
sensor=$root/src/chrono_sensor
# The n-th definition that starts with a pattern, up to its closing brace.
cut_from() { awk -v p="$2" -v n="$3" 'index($0, p) { if (++k == n) on = 1 } on { print } on && /^}/ { exit }' "$sensor/$1"; }
{
    sed -n '/^enum class LidarReturnMode/,/^};/p' "$sensor/sensors/ChLidarSensor.h"
    for type in RGBA8 DI XYZI; do
        awk -v p="^struct Pixel$type " '$0 ~ p { on = 1 } on { print } on && /^};/ { exit }' "$sensor/sensors/ChSensorBuffer.h"
    done
} > "$tmp/types.inc"
for file in lidar_reduce lidar_noise camera_noise grayscale phys_cam_ops; do sed -n '/^__global__/,/^}/p' "$sensor/cuda/$file.cu"; done > "$tmp/kernels.inc"
sed -n '/^__global__ void exposure_correct_kernel/,/^}/p' "$sensor/cuda/image_ops.cu" >> "$tmp/kernels.inc"
# The gain and the offset of ChFilterCameraExposureCorrect::Initialize.
grep -E '^ +m_[ab] = m_[ab]0 \* log2f' "$sensor/filters/ChFilterCameraExposure.cpp" > "$tmp/exposure.inc"
[ "$(wc -l < "$tmp/exposure.inc")" = 2 ]
sed -n '/^namespace {/,/^}  \/\/ namespace$/p' "$sensor/filters/ChFilterLidarReduce.cpp" > "$tmp/reduce.inc"
cut_from filters/ChFilterLidarReduce.cpp 'void ChFilterLidarReduce::Apply()' 1 > "$tmp/apply.inc"
cut_from filters/ChFilterLidarNoise.cpp 'void ChFilterLidarNoiseXYZI::Apply()' 1 >> "$tmp/apply.inc"
sed -n '/^namespace {/,/^}  \/\/ namespace$/p' "$sensor/filters/ChFilterCameraNoise.cpp" > "$tmp/cpu.inc"
for n in 1 2; do
    file=$([ $n = 1 ] && echo cpu || echo cuda)
    { for f in ChFilterCameraNoise.cpp:ChFilterCameraNoiseConstNormal ChFilterCameraNoise.cpp:ChFilterCameraNoisePixDep ChFilterGrayscale.cpp:ChFilterGrayscale; do
        cut_from "filters/${f%:*}" "void ${f#*:}::Apply()" $n
    done; } >> "$tmp/$file.inc"
done
sed -i 's/std::mt19937/Engine/; s/std::normal_distribution<float>/Normal/' "$tmp"/{apply,cpu}.inc
# The body of Gaussian1D, which is not a kernel.
awk '/Gaussian1D\(int x/ { on = 1; next } on && /^}/ { exit } on { print }' "$sensor/cuda/phys_cam_ops.cu" > "$tmp/gaussian.inc"
grep -q expf "$tmp/gaussian.inc"
cat > "$tmp/main.cpp" <<'CPP'
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <memory>
#include <random>
#include <vector>
#define __global__
#define CH_SENSOR_API
using std::abs;
using CUstream = int;
#include "types.inc"
std::minstd_rand engine;
float gaussian() {
    auto uniform = [] { return engine() / 2147483647.; };
    double radius = std::sqrt(-2 * std::log(uniform()));
    return float(radius * std::cos(2 * 3.14159265358979323846 * uniform()));
}
struct Engine {
    Engine(unsigned = 0) {}
};
struct Normal {
    float mean, sigma;
    Normal(float m, float s) : mean(m), sigma(s) {}
    float operator()(Engine&) { return gaussian() * sigma + mean; }
};
template <class T>
struct Device {
    std::shared_ptr<T[]> Buffer;
    unsigned Width, Height, LaunchedCount = 0, Beam_return_count = 0;
    float TimeStamp = 0;
    bool Dual_return = false;
    Device(unsigned w, unsigned h, size_t n) : Buffer(new T[n]()), Width(w), Height(h), Beam_return_count(unsigned(n)) {}
};
using SensorDeviceRGBA8Buffer = Device<PixelRGBA8>;
using SensorDeviceR8Buffer = Device<char>;
#define FILTERS \
    struct ChFilterLidarReduce { \
        LidarReturnMode m_ret; int m_reduce_radius; std::shared_ptr<Device<PixelDI>> m_buffer_in, m_buffer_out; \
        CUstream m_cuda_stream; void Apply(); \
    }; \
    struct ChFilterLidarNoiseXYZI { \
        float m_stdev_range, m_stdev_v_angle, m_stdev_h_angle, m_stdev_intensity; \
        std::shared_ptr<Device<PixelXYZI>> m_bufferInOut; Rng m_rng; CUstream m_cuda_stream; void Apply(); \
    }; \
    struct ChFilterCameraNoiseConstNormal { \
        float m_mean, m_stdev; std::shared_ptr<SensorDeviceRGBA8Buffer> m_rgba8InOut; \
        std::shared_ptr<SensorDeviceR8Buffer> m_r8InOut; Rng m_rng; CUstream m_cuda_stream; void Apply(); \
    }; \
    struct ChFilterCameraNoisePixDep { \
        float m_variance_slope, m_variance_intercept; std::shared_ptr<SensorDeviceRGBA8Buffer> m_rgba8InOut; \
        std::shared_ptr<SensorDeviceR8Buffer> m_r8InOut; Rng m_rng; CUstream m_cuda_stream; void Apply(); \
    }; \
    struct ChFilterGrayscale { \
        std::shared_ptr<SensorDeviceRGBA8Buffer> m_buffer_in; std::shared_ptr<SensorDeviceR8Buffer> m_buffer_out; \
        CUstream m_cuda_stream; void Apply(); \
    };
namespace cpu {
using Rng = Engine;
#include "reduce.inc"
FILTERS
#include "cpu.inc"
#include "apply.inc"
}  // namespace cpu
namespace cuda {
using std::acos, std::asin, std::cos, std::sin, std::sqrt;
struct curandState_t {};
using Rng = std::shared_ptr<curandState_t>;
struct Index { int x; } blockDim{0}, blockIdx{0}, threadIdx{0};
float curand_normal(curandState_t*) { return gaussian(); }
// The minimum and the maximum of CUDA take the number of a pair with a NaN.
float clamp(float v, float low, float high) { return std::fmax(low, std::fmin(v, high)); }
// CUDA has exp for a float argument.
inline float exp(float v) { return std::exp(v); }
template <class T>
T atomicAdd(T* address, T value) { T old = *address; *address += value; return old; }
// The buffers of the physics-based camera hold half floats. f32 values show more digits of the formulas.
using __half = float;
inline float __half2float(__half v) { return v; }
inline __half __float2half(float v) { return v; }
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif
inline __half Gaussian1D(int x, int kernel_size, float sigma) {
#include "gaussian.inc"
}
#define __syncthreads()
using std::max, std::min;
// CUDA compares a mixed pair as unsigned.
unsigned int min(unsigned int a, int b) { return std::min(a, (unsigned int)b); }
#include "kernels.inc"
template <class F>
void launch(int n, F kernel) {
    for (threadIdx.x = 0; threadIdx.x < n; threadIdx.x++) kernel();
}
#define REDUCE(name) \
    void cuda_lidar_##name##_reduce(void* in, void* out, int width, int height, int r, CUstream&) { \
        int w = width / (2 * r - 1), h = height / (2 * r - 1); \
        launch(w * h, [&] { name##_reduce_kernel((float*)in, (float*)out, w, h, r); }); \
    }
REDUCE(mean) REDUCE(strong) REDUCE(first) REDUCE(dual)
void cuda_lidar_noise_normal(float* p, int w, int h, float r, float v, float a, float i, curandState_t* s, CUstream&) {
    launch(w * h, [&] { lidar_normal_noise_kernel(p, w, h, r, v, a, i, s); });
}
void cuda_camera_noise_const_normal(unsigned char* p, int w, int h, float mean, float sigma, curandState_t* s, CUstream&) {
    launch(w * h, [&] { const_normal_noise_kernel(p, w, h, mean, sigma, s); });
}
void cuda_camera_noise_pixel_dependent(unsigned char* p, int w, int h, float a, float b, curandState_t* s, CUstream&) {
    launch(w * h, [&] { pix_dep_noise_kernel(p, w, h, a, b, s); });
}
void cuda_grayscale(void* in, void* out, int w, int h, CUstream&) {
    launch(w * h, [&] { grayscale_kernel((int*)in, (char*)out, w * h); });
}
FILTERS
#include "cuda.inc"
#define CHRONO_HAS_OPTIX
#include "apply.inc"
#undef CHRONO_HAS_OPTIX
}  // namespace cuda

FILE* out;
template <class T>
std::shared_ptr<Device<T>> copy(const std::vector<T>& v, unsigned w, unsigned h) {
    auto device = std::make_shared<Device<T>>(w, h, v.size());
    std::copy(v.begin(), v.end(), device->Buffer.get());
    return device;
}
void put(const PixelDI& p) { fprintf(out, ",%.9g,%.9g", p.range, p.intensity); }
void put(const PixelXYZI& p) { fprintf(out, ",%.9g,%.9g,%.9g,%.9g", p.x, p.y, p.z, p.intensity); }
void put(const PixelRGBA8& p) { fprintf(out, ",%d,%d,%d,%d", p.R, p.G, p.B, p.A); }
void put(char v) { fprintf(out, ",%d", (unsigned char)v); }
template <class T>
void end(const T* p, size_t n) {
    for (size_t i = 0; i < n; i++) put(p[i]);
    fputc('\n', out);
}
template <class Filter>
void reduce(int formulas, const std::vector<PixelDI>& samples, unsigned w, unsigned h, int r) {
    for (int mode = 0; mode < 5; mode++) {
        const unsigned d = 2 * r - 1;
        const size_t n = w * h * (mode == int(LidarReturnMode::DUAL_RETURN) ? 2 : 1);
        Filter f{LidarReturnMode(mode), r, copy(samples, w * d, h * d), std::make_shared<Device<PixelDI>>(w, h, n), 0};
        f.Apply();
        fprintf(out, "1,%d,%d", formulas, mode);
        end(f.m_buffer_out->Buffer.get(), n);
    }
}
template <class Filter>
void noise(int formulas, const std::vector<PixelXYZI>& points, unsigned seed, float r, float a, float v, float i) {
    engine.seed(seed);
    Filter f{r, v, a, i, copy(points, unsigned(points.size()), 1), {}, 0};
    f.Apply();
    fprintf(out, "3,%d", formulas);
    end(f.m_bufferInOut->Buffer.get(), points.size());
}
template <class Constant, class Pixel, class Gray>
void image(int formulas, const std::vector<PixelRGBA8>& pixels, unsigned w, unsigned h, unsigned seed,
           const std::vector<std::vector<float>>& models) {
    for (const auto& m : models) {
        engine.seed(seed);
        auto rgba = copy(pixels, w, h);
        if (m[0] == 0) Constant{m[1], m[2], rgba, {}, {}, 0}.Apply();
        else Pixel{m[1], m[2], rgba, {}, {}, 0}.Apply();
        fprintf(out, "5,%d,%g,%.9g,%.9g", formulas, m[0], m[1], m[2]);
        end(rgba->Buffer.get(), pixels.size());
    }
    Gray g{copy(pixels, w, h), std::make_shared<Device<char>>(w, h, pixels.size()), 0};
    g.Apply();
    fprintf(out, "6,%d", formulas);
    end(g.m_buffer_out->Buffer.get(), pixels.size());
}
int main(int, char** argv) {
    out = fopen(argv[1], "wb");
    std::minstd_rand random(7);
    auto uniform = [&] { return float(random() / 2147483647.); };
    for (int r = 1; r < 4; r++) {
        const unsigned w = 5, h = 3, d = 2 * r - 1;
        std::vector<PixelDI> samples;
        for (unsigned i = 0; i < w * h * d * d; i++) {
            // A beam without a return, weak returns, and clusters inside the 5 cm kernel.
            const unsigned beam = i / (w * d) / d * w + i % (w * d) / d;
            const float intensity = beam == 4 ? 0 : uniform() < .3f ? 0 : uniform() < .1f ? 5e-7f : uniform();
            samples.push_back({intensity > 0 ? 3 + beam + .5f * std::floor(3 * uniform()) + .06f * uniform() : 0, intensity});
        }
        fprintf(out, "0,%u,%u,%d", w, h, r);
        end(samples.data(), samples.size());
        reduce<cuda::ChFilterLidarReduce>(0, samples, w, h, r);
        reduce<cpu::ChFilterLidarReduce>(1, samples, w, h, r);
    }
    std::vector<PixelXYZI> points{{0, 0, 0, 1}, {5e-7f, 0, 0, 1}, {3, 4, 12, 5e-7f}, {3, 4, 12, 0}, {-2, -1e-3f, .1f, .5f}, {.02f, 0, 0, .4f}};
    for (int i = 0; i < 26; i++) points.push_back({8 * uniform() - 4, 8 * uniform() - 4, 4 * uniform() - 2, uniform()});
    const float sigmas[3][4] = {{.1f, .02f, .03f, .05f}, {0, .002f, 0, 0}, {.5f, 0, .1f, .3f}};
    for (int k = 0; k < 3; k++) {
        const auto& s = sigmas[k];
        fprintf(out, "2,%d,%.9g,%.9g,%.9g,%.9g", 42 + k, s[0], s[1], s[2], s[3]);
        end(points.data(), points.size());
        noise<cuda::ChFilterLidarNoiseXYZI>(0, points, 42 + k, s[0], s[1], s[2], s[3]);
        noise<cpu::ChFilterLidarNoiseXYZI>(1, points, 42 + k, s[0], s[1], s[2], s[3]);
    }
    std::vector<PixelRGBA8> pixels;
    for (int i = 0; i < 48; i++) {
        PixelRGBA8 p;
        p.R = (unsigned char)(255 * uniform()), p.G = (unsigned char)(255 * uniform()), p.B = (unsigned char)(255 * uniform());
        if (i == 0) p.R = p.G = p.B = 0;
        if (i == 1) p.R = p.G = p.B = 255;
        p.A = (unsigned char)(5 * i);
        pixels.push_back(p);
    }
    fprintf(out, "4,%d", 11);
    end(pixels.data(), pixels.size());
    image<cuda::ChFilterCameraNoiseConstNormal, cuda::ChFilterCameraNoisePixDep, cuda::ChFilterGrayscale>(
        0, pixels, 8, 6, 11, {{0, .05f, .1f}, {0, -.1f, 0}, {1, .01f, .0004f}});
    image<cpu::ChFilterCameraNoiseConstNormal, cpu::ChFilterCameraNoisePixDep, cpu::ChFilterGrayscale>(
        1, pixels, 8, 6, 11, {{0, 5, 12}, {0, -20, 0}, {1, 30, 2}});
    {   // ChFilterCameraExposureCorrect: one image with all values, and one with a saturated red channel.
        struct Exposure { float m_a0, m_a1, m_a2, m_b0, m_b1, m_b2, m_expsr_time, m_a = 0, m_b = 0; };
        std::vector<PixelRGBA8> saturated = pixels;
        for (size_t i = 0; i < saturated.size(); i++) saturated[i].R = i % 3 ? 255 : 0;
        const float sets[3][7] = {{.1f, -.2f, .9f, .05f, -.3f, .1f, .032f}, {1.2f, .3f, -.5f, -.2f, .1f, .4f, .008f}, {0, 0, 1, 0, 0, 0, 1}};
        for (const auto& image : {pixels, saturated}) {
            for (const auto& c : sets) {
                Exposure e{c[0], c[1], c[2], c[3], c[4], c[5], c[6]};
                {
                    float &m_a = e.m_a, &m_b = e.m_b, &m_a0 = e.m_a0, &m_a2 = e.m_a2, &m_b0 = e.m_b0, &m_b2 = e.m_b2;
                    float &m_expsr_time = e.m_expsr_time;
#include "exposure.inc"
                }
                fprintf(out, "9");
                for (float v : c) fprintf(out, ",%.9g", v);
                fprintf(out, ",%.9g,%.9g", e.m_a, e.m_b);
                end(image.data(), image.size());
                std::vector<PixelRGBA8> result = image;
                float means[3] = {0, 0, 0};
                int counts[3] = {0, 0, 0};
                auto* bytes = (unsigned char*)result.data();
                const size_t n = result.size();
                cuda::launch(int(n), [&] { cuda::exposure_correct_kernel_1(bytes, n, means, counts); });
                cuda::launch(int(n), [&] { cuda::exposure_correct_kernel_2(bytes, n, e.m_a, e.m_a1, e.m_b, e.m_b1, means, counts); });
                fprintf(out, "10");
                end(result.data(), n);
            }
        }
    }
    {   // Filters that exist in CUDA only.
        const int w = 16, h = 12;
        // One more row for the reads after the image.
        std::vector<float> image(4 * w * (h + 2), 0.f);
        engine.seed(77);
        fprintf(out, "7,%d,%d,%d", 99, w, h);
        for (int i = 0; i < 4 * w * h; i++) {
            float v = float(engine() % 1000) / 1000;
            image[i] = i % 4 < 3 ? v : i % 28 == 3 ? 0 : .3f + 9 * v;
            fprintf(out, ",%.9g", image[i]);
        }
        fputc('\n', out);
        auto filter = [&](int kind, std::vector<float> p, bool copied) {
            std::vector<float> from = image, to(image.size());
            engine.seed(99);
            p.resize(10);
            float* in = from.data();
            cuda::curandState_t states[w * h];
            cuda::launch(w * h, [&] {
                using namespace cuda;
                if (kind == 0) cuda_phys_cam_defocus_blur_kernel(in, to.data(), w, h, p[0], p[1], p[2], p[3], p[4], p[5]);
                if (kind == 1) cuda_phys_cam_vignetting_kernel(in, w, h, p[0], p[1], p[2]);
                if (kind == 2) cuda_phys_cam_aggregator_kernel(in, w, h, p[0], p[1], p[2], p[3], &p[4], p[7]);
                if (kind == 3) cuda_phys_cam_noise_kernel(in, w, h, p[0], &p[1], &p[4], &p[7], states, states);
                if (kind == 4) cuda_phys_cam_expsr2dv_kernel_gamma(in, to.data(), w, h, p[0], &p[1], &p[4], p[7]);
                if (kind == 5) cuda_phys_cam_expsr2dv_kernel_sigmoid(in, to.data(), w, h, p[0], &p[1], &p[4]);
                if (kind == 6) cuda_phys_cam_expsr2dv_kernel_linear(in, to.data(), w, h, p[0], &p[1], &p[4]);
            });
            fprintf(out, "8,%d", kind);
            for (float v : p) fprintf(out, ",%.9g", v);
            const std::vector<float>& result = copied ? to : from;
            for (int i = 0; i < 4 * w * h; i++) fprintf(out, ",%.9g", result[i]);
            fputc('\n', out);
        };
        filter(0, {.05f, 2, 1.8f, 5e-5f, 1, 0}, true);
        filter(0, {.05f, 2, 1.8f, 5e-5f, .4f, 1.5f}, true);
        filter(1, {.02f, .012f, .8f}, false);
        filter(2, {2.8f, .01f, 4e-6f, 5e9f, .4f, .55f, .3f, 1e3f}, false);
        filter(3, {.5f, .1f, .2f, .05f, .3f, .2f, .1f, .02f, .01f, .03f}, false);
        filter(4, {4000, .01f, .012f, .009f, .05f, .02f, 0, 1.4f}, true);
        filter(5, {2, 1.5f, 2, 1, -1, -2, .5f}, true);
        filter(6, {.5f, 1, 2, 3, .1f, 0, -.1f}, true);
    }
    fclose(out);
}
CPP
"$compiler" -std=c++17 -O1 -ffp-contract=off -fno-strict-aliasing -I"$tmp" "$tmp/main.cpp" -o "$tmp/main"
"$tmp/main" "$out/sensor-formulas.csv"
