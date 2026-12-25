#!/usr/bin/env bash
# Usage: bash src/tests/rust/sensor-image-ops.sh BUILD OUT (shared Chrono_core)
# The image conversions of ChFilterImageOps and the images that ChFilterVisualize shows. The filter classes are the ones
# of the build without OptiX, compiled as they are; the CUDA kernels of image_ops.cu run on the host with half floats
# whose operators round to a half float, as the ones of cuda_fp16.h; the images hold values of half floats; the conversion chain of ChFilterVisualize::Apply is cut out of the function, without its window.
# Headerless rows of OUT/cpp.csv:
#   0,case,width,height,(r,g,b,d)...        an image of floats; its depth is d and its normal (r,g,b)
#   1,case,width,height,(r,g,b,a)...        an image of bytes; its gray image is the first width * height bytes
#   2,case,formulas,op,a,b,output...        formulas 0 CUDA, 1 the other back-ends; op on image 0:
#       0 Half4ToRGBA8, 1 Half4ToRGBA16, 2 RGBDHalf4ToImageHalf4, 3 RGBDHalf4ToR8 (CUDA: a = 1 when the kernel takes
#       the range of all four channels as compiled, 0 the range of the depth alone), 4 DepthToRGBA8, 5 NormalToRGBA8;
#       on image 1: 6 ImageResize to a by b, 7 the same on gray, 8 ImgAlias by a factor a, 9 the same on gray
#   3,case,kind,output...                   the RGBA8 image that ChFilterVisualize uploads for a buffer kind of
#       BufferKind::ALL: 0 the gray image, 1 image 1, 2 unsigned shorts of 256 times a byte of image 1 plus the byte at
#       the same place from its end, 3 image 0, 5 the bytes of image 1 as two unsigned shorts, 6 the depth, 8 the
#       normal, 9 (r,g) as range and intensity, 11 (r,b) as range and amplitude
# NaN and infinities print as nan, inf and -inf.
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=${CXX:-$(setting CMAKE_CXX_COMPILER)}
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
host=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/optix-host
tmp=$(mktemp -d "${TMPDIR:-/tmp}/sensor-image-ops.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
sensor=$root/src/chrono_sensor
mkdir -p "$tmp/chrono_sensor"
printf '#include "chrono/ChConfig.h"\n#define CHRONO_HAS_VULKAN_RT\n' > "$tmp/chrono_sensor/ChConfigSensor.h"
for k in image_alias_kernel image_half4_to_uchar4_kernel depth_to_uchar4_kernel normal_to_uchar4_kernel \
    RGBDhalf4_to_Half4_kernel RGBDhalf4_to_uchar_kernel cuda_image_half4_to_uint16_t4_kernel; do
    sed -n "/^__global__ void $k(/,/^}/p" "$sensor/cuda/image_ops.cu"
done > "$tmp/kernels.inc"
[ "$(grep -c '^__global__' "$tmp/kernels.inc")" = 7 ]
# The compiled range of the depth image: thrust::minmax_element over the whole RGBD buffer.
grep -q 'thrust::minmax_element(buf_in_thrust.begin(), buf_in_thrust.end())' "$sensor/cuda/image_ops.cu"
sed -n '/^uint8_t ToByte(float v) {/,/^}/p; /^PixelRGBA8 MakeRGBA(/,/^}/p' "$sensor/filters/ChFilterVisualize.cpp" > "$tmp/bytes.inc"
awk '/if \(m_bufferRGBA8 && m_bufferRGBA8->Buffer\) \{/ { on = 1 } on && /if \(!data\)/ { exit } on { print }' \
    "$sensor/filters/ChFilterVisualize.cpp" > "$tmp/show.inc"
[ "$(grep -c 'else if (m_buffer' "$tmp/show.inc")" = 8 ]
cat > "$tmp/main.cpp" <<'CPP'
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <limits>
#include <random>
#include <vector>
#include "vector_types.h"
namespace fp16 {
#include "cuda_fp16.h"
}
#include "chrono_sensor/filters/ChFilterImageOps.h"
#include "chrono_sensor/sensors/ChSensorBuffer.h"
using namespace chrono::sensor;
namespace cuda {
struct Index { int x; };
Index blockDim{1}, blockIdx{0}, threadIdx{0};
struct __half {
    float value;
    __half() = default;
    __half(float v) : value(fp16::__half2float(fp16::__float2half(v))) {}
    operator float() const { return value; }
};
__half operator-(const __half& a, const __half& b) { return a.value - b.value; }
__half operator/(const __half& a, const __half& b) { return a.value / b.value; }
float __half2float(__half v) { return v; }
float clamp(float v, float low, float high) { return std::fmax(low, std::fmin(v, high)); }
#define __global__ static
#include "kernels.inc"
template <class F> void launch(int n, F kernel) {
    for (threadIdx.x = 0; threadIdx.x < n; threadIdx.x++) kernel();
}
}  // namespace cuda
#include "bytes.inc"
template <class T> static std::shared_ptr<T[]> array(const void* from, size_t n) {
    std::shared_ptr<T[]> p(new T[n]);
    std::memcpy((void*)p.get(), from, n * sizeof(T));
    return p;
}
template <class B, class T> static std::shared_ptr<B> buffer(unsigned w, unsigned h, const void* from) {
    auto b = std::make_shared<B>();
    b->Width = w;
    b->Height = h;
    b->Buffer = array<T>(from, w * h);
    return b;
}
static void print(const uint8_t* v, size_t n) { for (size_t i = 0; i < n; i++) std::printf(",%d", v[i]); std::puts(""); }
static void print(const uint16_t* v, size_t n) { for (size_t i = 0; i < n; i++) std::printf(",%d", v[i]); std::puts(""); }
static void print(const float* v, size_t n) { for (size_t i = 0; i < n; i++) std::printf(",%.9g", v[i]); std::puts(""); }
struct Show {
    std::shared_ptr<SensorDeviceRGBA8Buffer> m_bufferRGBA8;
    std::shared_ptr<SensorDeviceR8Buffer> m_bufferR8;
    std::shared_ptr<SensorDeviceRGBA16Buffer> m_bufferRGBA16;
    std::shared_ptr<SensorDeviceRGBDHalf4Buffer> m_bufferRGBDHalf4;
    std::shared_ptr<SensorDeviceSemanticBuffer> m_bufferSemantic;
    std::shared_ptr<SensorDeviceDepthBuffer> m_bufferDepth;
    std::shared_ptr<SensorDeviceNormalBuffer> m_bufferNormal;
    std::shared_ptr<SensorDeviceDIBuffer> m_bufferDI;
    std::shared_ptr<SensorDeviceRadarBuffer> m_bufferRadar;
    void operator()(int n, int kind) {
        using GLsizei = int;
        const int GL_UNSIGNED_SHORT = 1;
        std::vector<PixelRGBA8> scratch;
        const void* data = nullptr;
        GLsizei width = 0, height = 0;
        int type = 0;
#include "show.inc"
        std::printf("3,%d,%d", n, kind);
        std::vector<uint8_t> shown((const uint8_t*)data, (const uint8_t*)data + 4 * width * height);
        // OpenGL converts the unsigned shorts of the upload to the 8 bits of the texture: c / 65535 to the nearest byte.
        if (type == GL_UNSIGNED_SHORT)
            for (size_t i = 0; i < shown.size(); i++) shown[i] = (uint8_t)std::lround(((const uint16_t*)data)[i] / 65535. * 255.);
        print(shown.data(), shown.size());
    }
};
static void row(int n, int formulas, int op, int a = 0, int b = 0) { std::printf("2,%d,%d,%d,%d,%d", n, formulas, op, a, b); }
template <class Out, class Filter, class In> static std::shared_ptr<Out> apply(Filter&& filter, std::shared_ptr<In> in) {
    std::shared_ptr<SensorBuffer> b = in;
    filter.Initialize(nullptr, b);
    filter.Apply();
    return std::dynamic_pointer_cast<Out>(b);
}
int main() {
    std::minstd_rand engine(3);
    std::uniform_real_distribution<float> unit(-0.25f, 1.25f);
    const int sizes[][2] = {{4, 4}, {6, 4}, {1, 1}, {5, 3}, {8, 6}, {4, 2}, {2, 2}, {3, 1}};
    const float inf = std::numeric_limits<float>::infinity(), nan = std::numeric_limits<float>::quiet_NaN();
    for (int n = 0; n < 8; n++) {
        const int w = sizes[n][0], h = sizes[n][1], N = w * h;
        std::vector<float> f(4 * N);
        for (int i = 0; i < N; i++) {
            for (int c = 0; c < 3; c++) f[4 * i + c] = unit(engine);
            f[4 * i + 3] = 2.f + 3.f * unit(engine);
        }
        for (auto& v : f) v = cuda::__half(v);
        // Case 3 has one depth; case 5 has values that are not finite; case 6 has one value in all channels; a third of
        // the range of case 7 is not a half float.
        if (n == 3) for (int i = 0; i < N; i++) f[4 * i + 3] = 2.5f;
        if (n == 5) { f[0] = nan; f[5] = inf; f[10] = -inf; f[3] = inf; f[7] = nan; f[11] = -inf; }
        if (n == 6) std::fill(f.begin(), f.end(), 2.5f);
        if (n == 7) f = {0, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 3};
        std::vector<uint8_t> bytes(4 * N);
        for (auto& v : bytes) v = (uint8_t)(engine() >> 7);
        std::printf("0,%d,%d,%d", n, w, h);
        print(f.data(), 4 * N);
        std::printf("1,%d,%d,%d", n, w, h);
        print(bytes.data(), 4 * N);
        std::vector<float> depth(N), normal(3 * N), di(2 * N);
        std::vector<RadarReturn> radar(N, RadarReturn{});
        for (int i = 0; i < N; i++) {
            depth[i] = f[4 * i + 3];
            for (int c = 0; c < 3; c++) normal[3 * i + c] = f[4 * i + c];
            di[2 * i] = f[4 * i];
            di[2 * i + 1] = f[4 * i + 1];
            radar[i].range = f[4 * i];
            radar[i].amplitude = f[4 * i + 2];
        }
        auto image = buffer<SensorDeviceHalf4Buffer, PixelHalf4>(w, h, f.data());
        auto rgbd = buffer<SensorDeviceRGBDHalf4Buffer, PixelRGBDHalf4>(w, h, f.data());
        auto range = buffer<SensorDeviceDepthBuffer, PixelDepth>(w, h, depth.data());
        auto normals = buffer<SensorDeviceNormalBuffer, PixelNormal>(w, h, normal.data());
        auto color = buffer<SensorDeviceRGBA8Buffer, PixelRGBA8>(w, h, bytes.data());
        auto gray = buffer<SensorDeviceR8Buffer, char>(w, h, bytes.data());
        // The classes without OptiX.
        auto rgba = [&](std::shared_ptr<SensorDeviceRGBA8Buffer> b) { print((uint8_t*)b->Buffer.get(), 4 * b->Width * b->Height); };
        auto one = [&](std::shared_ptr<SensorDeviceR8Buffer> b) { print((uint8_t*)b->Buffer.get(), b->Width * b->Height); };
        row(n, 1, 0); rgba(apply<SensorDeviceRGBA8Buffer>(ChFilterImageHalf4ToRGBA8(), image));
        row(n, 1, 1); print((uint16_t*)apply<SensorDeviceRGBA16Buffer>(ChFilterImageHalf4ToRGBA16(), image)->Buffer.get(), 4 * N);
        row(n, 1, 2); print((float*)apply<SensorDeviceHalf4Buffer>(ChFilterRGBDHalf4ToImageHalf4(), rgbd)->Buffer.get(), 4 * N);
        row(n, 1, 3); one(apply<SensorDeviceR8Buffer>(ChFilterRGBDHalf4ToR8(), rgbd));
        row(n, 1, 4); rgba(apply<SensorDeviceRGBA8Buffer>(ChFilterDepthToRGBA8(), range));
        row(n, 1, 5); rgba(apply<SensorDeviceRGBA8Buffer>(ChFilterNormalToRGBA8(), normals));
        const int to[][2] = {{3, 2}, {7, 5}, {w, h}};
        for (auto& t : to) {
            row(n, 1, 6, t[0], t[1]); rgba(apply<SensorDeviceRGBA8Buffer>(ChFilterImageResize(t[0], t[1]), color));
            row(n, 1, 7, t[0], t[1]); one(apply<SensorDeviceR8Buffer>(ChFilterImageResize(t[0], t[1]), gray));
        }
        for (int factor : {1, 2, 3, 9}) {
            row(n, 1, 8, factor); rgba(apply<SensorDeviceRGBA8Buffer>(ChFilterImgAlias(factor), color));
            row(n, 1, 9, factor); one(apply<SensorDeviceR8Buffer>(ChFilterImgAlias(factor), gray));
        }
        // What the window shows.
        { Show s; s.m_bufferR8 = gray; s(n, 0); }
        { Show s; s.m_bufferRGBA8 = color; s(n, 1); }
        std::vector<uint16_t> wide(4 * N);
        for (int i = 0; i < 4 * N; i++) wide[i] = (uint16_t)(256 * bytes[i] + bytes[4 * N - 1 - i]);
        { Show s; s.m_bufferRGBA16 = buffer<SensorDeviceRGBA16Buffer, PixelRGBA16>(w, h, wide.data()); s(n, 2); }
        { Show s; s.m_bufferRGBDHalf4 = rgbd; s(n, 3); }
        { Show s; s.m_bufferSemantic = buffer<SensorDeviceSemanticBuffer, PixelSemantic>(w, h, bytes.data()); s(n, 5); }
        { Show s; s.m_bufferDepth = range; s(n, 6); }
        { Show s; s.m_bufferNormal = normals; s(n, 8); }
        { Show s; s.m_bufferDI = buffer<SensorDeviceDIBuffer, PixelDI>(w, h, di.data()); s(n, 9); }
        { Show s; s.m_bufferRadar = buffer<SensorDeviceRadarBuffer, RadarReturn>(w, h, radar.data()); s(n, 11); }
        // The kernels, on finite images; one depth gives them a zero range.
        if (n == 5) continue;
        std::vector<uint8_t> u(4 * N);
        std::vector<uint16_t> s(4 * N);
        std::vector<cuda::__half> half(f.begin(), f.end()), g(4 * N);
        cuda::launch(4 * N, [&] { cuda::image_half4_to_uchar4_kernel(half.data(), u.data(), 4 * N); });
        row(n, 0, 0); print(u.data(), 4 * N);
        cuda::launch(4 * N, [&] { cuda::cuda_image_half4_to_uint16_t4_kernel(half.data(), s.data(), 4 * N); });
        row(n, 0, 1); print(s.data(), 4 * N);
        cuda::launch(N, [&] { cuda::RGBDhalf4_to_Half4_kernel(half.data(), g.data(), N); });
        row(n, 0, 2); print((const float*)g.data(), 4 * N);
        cuda::launch(N, [&] { cuda::normal_to_uchar4_kernel(normal.data(), u.data(), N); });
        row(n, 0, 5); print(u.data(), 4 * N);
        auto all = std::minmax_element(f.begin(), f.end());
        cuda::launch(N, [&] { cuda::RGBDhalf4_to_uchar_kernel(half.data(), u.data(), *all.first, *all.second, N); });
        row(n, 0, 3, 1); print(u.data(), N);
        if (n != 3 && n != 6 && N > 1) {
            auto d = std::minmax_element(depth.begin(), depth.end());
            cuda::launch(N, [&] { cuda::RGBDhalf4_to_uchar_kernel(half.data(), u.data(), *d.first, *d.second, N); });
            row(n, 0, 3, 0); print(u.data(), N);
            cuda::launch(N, [&] { cuda::depth_to_uchar4_kernel(depth.data(), u.data(), *d.first, *d.second, N); });
            row(n, 0, 4); print(u.data(), 4 * N);
        }
        if (w % 2 == 0 && h % 2 == 0) {
            cuda::launch(N, [&] { cuda::image_alias_kernel(bytes.data(), u.data(), w / 2, h / 2, 2, 4); });
            row(n, 0, 8, 2); print(u.data(), N);
        }
    }
}
CPP
"$compiler" -std=c++17 -O1 -w -ffp-contract=off -DChApiEXPORT= -DChApiIMPORT= -I"$tmp" -I"$host" -I"$root/src" -I"$build" -isystem "$eigen" \
    -I"$root/src/chrono_thirdparty/yaml-cpp/include" \
    "$tmp/main.cpp" "$sensor"/filters/{ChFilterImageOps,ChFilter}.cpp "$sensor"/sensors/ChSensor.cpp \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/main"
"$tmp/main" > "$out/cpp.csv"
