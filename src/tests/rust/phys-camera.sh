#!/usr/bin/env bash
# Usage: bash src/tests/rust/phys-camera.sh BUILD OUT (shared Chrono_core)
# The filter chain of ChPhysCameraSensor on the OptiX path. ChPhysCameraSensor.cpp is compiled as it is, against filter
# classes that record the parameters that the sensor hands them and apply the kernels of phys_cam_ops.cu and the
# conversions of image_ops.cu, compiled for the host. The buffers hold f32 where the GPU holds half floats, as in
# sensor-formulas.sh; two rows of zeros after the image take the reads of the blur kernel past its border (the
# kernel reads one column and one row after its window). curand_normal draws from the same portable generator, seeded with the FPN seed of the noise
# filter. Headerless OUT/phys-camera.csv:
#   0,width,height,RGBD values...                        the rendered image, distance in metres in the fourth channel
#   1,case,flags (5),hFOV,collection window,lag,filters,FPN seed of the noise filter,
#     defocus (6),vignetting (3),aggregator (8),noise (10),response (9)   the parameters each filter holds, zero for an
#                                                                          absent filter; flags defocus vignetting
#                                                                          aggregator noise response
#   2,case,values...                                     the Half4 image before the last conversion (4 per pixel)
#   3,case,values...                                     the RGBA16 image of the sensor
#   4,case                                               the chain threw (an invalid response curve)
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=${CXX:-$(setting CMAKE_CXX_COMPILER)}
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/phys-camera.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
sensor="$root/src/chrono_sensor"
fake="$tmp/fake/chrono_sensor"
mkdir -p "$fake/sensors" "$fake/filters"
sed -n '/^__global__/,/^}/p' "$sensor/cuda/phys_cam_ops.cu" > "$tmp/kernels.inc"
awk '/Gaussian1D\(int x/ { on = 1; next } on && /^}/ { exit } on { print }' "$sensor/cuda/phys_cam_ops.cu" > "$tmp/gaussian.inc"
sed -n '/^__global__ void RGBDhalf4_to_Half4_kernel/,/^}/p; /^__global__ void cuda_image_half4_to_uint16_t4_kernel/,/^}/p' \
    "$sensor/cuda/image_ops.cu" > "$tmp/convert.inc"
for f in kernels gaussian convert; do test -s "$tmp/$f.inc"; done
test "$(grep -c '^__global__' "$tmp/convert.inc")" = 2
# No back-end: ChPhysCameraSensorBase is ChSensor, and the render types come from ChSensorRenderTypes.h.
cat > "$fake/ChConfigSensor.h" <<'H'
#pragma once
#define CH_SENSOR_API
H
cat > "$fake/sensors/ChSensor.h" <<'H'
#pragma once
#include <list>
#include <memory>
#include <vector>
#include "chrono/core/ChFrame.h"
namespace chrono {
class ChBody;
namespace sensor {
// The image between two filters: 4 floats per pixel, or 4 unsigned shorts at the end.
struct Image {
    unsigned w = 0, h = 0;
    std::vector<float> f;
    std::vector<uint16_t> u;
};
class ChFilter {
  public:
    explicit ChFilter(std::string name = "") : m_name(name) {}
    virtual ~ChFilter() = default;
    virtual void Apply(Image& image) = 0;
    // The parameters in the order of the table, and the slot of the filter.
    virtual int Slot() const { return -1; }
    virtual std::vector<float> Values() const { return {}; }
    std::string m_name;
};
class ChSensor {
  public:
    ChSensor(std::shared_ptr<ChBody>, float, ChFrame<double>) {}
    virtual ~ChSensor() = default;
    void SetLag(float t) { m_lag = t; }
    void SetCollectionWindow(float t) { m_window = t; }
    std::list<std::shared_ptr<ChFilter>> GetFilterList() const { return m_filters; }
    float m_lag = -1, m_window = -1;
    std::list<std::shared_ptr<ChFilter>> m_filters;
};
}  // namespace sensor
}  // namespace chrono
H
# Filters that record their parameters and run the host kernels. Constructor and setter signatures are the ones of the
# headers in chrono_sensor/filters.
cat > "$fake/filters/kernels.h" <<'H'
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <random>
#include <stdexcept>
#include "chrono/core/ChVector3.h"
#include "chrono_sensor/sensors/ChSensor.h"
namespace host {
extern std::minstd_rand engine;
float gaussian();
using std::max, std::min;
struct curandState_t {};
struct Index { int x; };
extern Index blockDim, blockIdx, threadIdx;
inline float curand_normal(curandState_t*) { return gaussian(); }
inline float clamp(float v, float low, float high) { return std::fmax(low, std::fmin(v, high)); }
using __half = float;
inline float __half2float(__half v) { return v; }
inline __half __float2half(float v) { return v; }
#define __global__ inline
#define __device__
#define __syncthreads()
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif
inline unsigned int min(unsigned int a, int b) { return std::min(a, (unsigned int)b); }
inline __half Gaussian1D(int x, int kernel_size, float sigma) {
#include "gaussian.inc"
}
#include "kernels.inc"
#include "convert.inc"
template <class F>
void launch(int n, F kernel) {
    for (threadIdx.x = 0; threadIdx.x < n; threadIdx.x++) kernel();
}
}  // namespace host
H
filter() {  # name, slot, members, constructor parameters, constructor body, setters, values, apply
    cat > "$fake/filters/$1.h" <<H
#pragma once
#include "chrono_sensor/filters/kernels.h"
namespace chrono {
namespace sensor {
class $1 : public ChFilter {
  public:
    $1($4, std::string name = "") : ChFilter(name) { $5 }
    $6
    int Slot() const override { return $2; }
    std::vector<float> Values() const override { return {$7}; }
    void Apply(Image& im) override {
        using namespace host;
        const unsigned w = im.w, h = im.h;
        (void)w; (void)h;
        $8
    }
    $3
};
}  // namespace sensor
}  // namespace chrono
H
}
filter ChFilterPhysCameraDefocusBlur 0 \
    'float m_focal_length, m_focus_dist, m_aperture_num, m_pixel_size, m_defocus_gain, m_defocus_bias;' \
    'float focal_length, float focus_dist, float aperture_num, float pixel_size, float defocus_gain, float defocus_bias' \
    'm_focal_length = focal_length; m_focus_dist = focus_dist; m_aperture_num = aperture_num; m_pixel_size = pixel_size; m_defocus_gain = defocus_gain; m_defocus_bias = defocus_bias;' \
    'void SetFilterCtrlParameters(float focal_length, float focus_dist, float aperture_num) { m_focal_length = focal_length; m_focus_dist = focus_dist; m_aperture_num = aperture_num; }
    void SetFilterModelParameters(float pixel_size, float defocus_gain, float defocus_bias) { m_pixel_size = pixel_size; m_defocus_gain = defocus_gain; m_defocus_bias = defocus_bias; }' \
    'm_focal_length, m_focus_dist, m_aperture_num, m_pixel_size, m_defocus_gain, m_defocus_bias' \
    'std::vector<float> to(im.f.size()); launch(w * h, [&] { cuda_phys_cam_defocus_blur_kernel(im.f.data(), to.data(), w, h, m_focal_length, m_focus_dist, m_aperture_num, m_pixel_size, m_defocus_gain, m_defocus_bias); }); im.f = to;'
filter ChFilterPhysCameraVignetting 1 \
    'float m_focal_length, m_sensor_width, m_vignetting_gain;' \
    'float focal_length, float sensor_width, float vignetting_gain' \
    'm_focal_length = focal_length; m_sensor_width = sensor_width; m_vignetting_gain = vignetting_gain;' \
    'void SetFilterCtrlParameters(float focal_length) { m_focal_length = focal_length; }
    void SetFilterModelParameters(float sensor_width, float vignetting_gain) { m_sensor_width = sensor_width; m_vignetting_gain = vignetting_gain; }' \
    'm_focal_length, m_sensor_width, m_vignetting_gain' \
    'launch(w * h, [&] { cuda_phys_cam_vignetting_kernel(im.f.data(), w, h, m_focal_length, m_sensor_width, m_vignetting_gain); });'
filter ChFilterPhysCameraAggregator 2 \
    'float m_aperture_num, m_expsr_time, m_pixel_size, m_max_scene_light_amount, m_rgb_QEs[3], m_aggregator_gain;' \
    'float aperture_num, float expsr_time, float pixel_size, float max_scene_light_amount, ChVector3f rgb_QE_vec, float aggregator_gain' \
    'm_aperture_num = aperture_num; m_expsr_time = expsr_time; m_pixel_size = pixel_size; m_max_scene_light_amount = max_scene_light_amount; m_rgb_QEs[0] = rgb_QE_vec.x(); m_rgb_QEs[1] = rgb_QE_vec.y(); m_rgb_QEs[2] = rgb_QE_vec.z(); m_aggregator_gain = aggregator_gain;' \
    'void SetFilterCtrlParameters(float aperture_num, float expsr_time) { m_aperture_num = aperture_num; m_expsr_time = expsr_time; }
    void SetFilterModelParameters(float pixel_size, float max_scene_light_amount, ChVector3f rgb_QE_vec, float aggregator_gain) { m_pixel_size = pixel_size; m_max_scene_light_amount = max_scene_light_amount; m_rgb_QEs[0] = rgb_QE_vec.x(); m_rgb_QEs[1] = rgb_QE_vec.y(); m_rgb_QEs[2] = rgb_QE_vec.z(); m_aggregator_gain = aggregator_gain; }' \
    'm_aperture_num, m_expsr_time, m_pixel_size, m_max_scene_light_amount, m_rgb_QEs[0], m_rgb_QEs[1], m_rgb_QEs[2], m_aggregator_gain' \
    'float q[3] = {m_rgb_QEs[0], m_rgb_QEs[1], m_rgb_QEs[2]}; launch(w * h, [&] { cuda_phys_cam_aggregator_kernel(im.f.data(), w, h, m_aperture_num, m_expsr_time, m_pixel_size, m_max_scene_light_amount, q, m_aggregator_gain); });'
filter ChFilterPhysCameraNoise 3 \
    'float m_expsr_time, m_dark_currents[3], m_noise_gains[3], m_STD_reads[3]; unsigned int m_FPN_seed;' \
    'float expsr_time, ChVector3f dark_current_vec, ChVector3f noise_gain_vec, ChVector3f STD_read_vec, unsigned int FPN_seed' \
    'm_expsr_time = expsr_time; m_FPN_seed = FPN_seed; SetFilterModelParameters(dark_current_vec, noise_gain_vec, STD_read_vec);' \
    'void SetFilterCtrlParameters(float expsr_time) { m_expsr_time = expsr_time; }
    void SetFilterModelParameters(ChVector3f d, ChVector3f g, ChVector3f r) { for (int i = 0; i < 3; i++) { m_dark_currents[i] = d[i]; m_noise_gains[i] = g[i]; m_STD_reads[i] = r[i]; } }' \
    'm_expsr_time, m_dark_currents[0], m_dark_currents[1], m_dark_currents[2], m_noise_gains[0], m_noise_gains[1], m_noise_gains[2], m_STD_reads[0], m_STD_reads[1], m_STD_reads[2]' \
    'engine.seed(m_FPN_seed); curandState_t s[1]; float d[3], g[3], r[3]; for (int i = 0; i < 3; i++) { d[i] = m_dark_currents[i]; g[i] = m_noise_gains[i]; r[i] = m_STD_reads[i]; } launch(w * h, [&] { cuda_phys_cam_noise_kernel(im.f.data(), w, h, m_expsr_time, d, g, r, s, s); });'
filter ChFilterPhysCameraExpsrToDV 4 \
    'float m_ISO, m_expsr2dv_gains[3], m_expsr2dv_biases[3], m_expsr2dv_gamma; int m_crf_type;' \
    'float ISO, ChVector3f expsr2dv_gain_vec, ChVector3f expsr2dv_bias_vec, float expsr2dv_gamma, int crf_type' \
    'm_ISO = ISO; SetFilterModelParameters(expsr2dv_gain_vec, expsr2dv_bias_vec, expsr2dv_gamma, crf_type);' \
    'void SetFilterCtrlParameters(float ISO) { m_ISO = ISO; }
    void SetFilterModelParameters(ChVector3f g, ChVector3f b, float gamma, int crf_type) { for (int i = 0; i < 3; i++) { m_expsr2dv_gains[i] = g[i]; m_expsr2dv_biases[i] = b[i]; } m_expsr2dv_gamma = gamma; m_crf_type = crf_type; }' \
    'm_ISO, m_expsr2dv_gains[0], m_expsr2dv_gains[1], m_expsr2dv_gains[2], m_expsr2dv_biases[0], m_expsr2dv_biases[1], m_expsr2dv_biases[2], m_expsr2dv_gamma, float(m_crf_type)' \
    'std::vector<float> to(im.f.size()); float* g = m_expsr2dv_gains; float* b = m_expsr2dv_biases; float* in = im.f.data();
        if (m_crf_type == 0) launch(w * h, [&] { cuda_phys_cam_expsr2dv_kernel_gamma(in, to.data(), w, h, m_ISO, g, b, m_expsr2dv_gamma); });
        else if (m_crf_type == 1) launch(w * h, [&] { cuda_phys_cam_expsr2dv_kernel_sigmoid(in, to.data(), w, h, m_ISO, g, b); });
        else if (m_crf_type == 2) launch(w * h, [&] { cuda_phys_cam_expsr2dv_kernel_linear(in, to.data(), w, h, m_ISO, g, b); });
        else throw std::runtime_error("Invalid camera response function type");
        im.f = to;'
cat > "$fake/filters/ChFilterImageOps.h" <<'H'
#pragma once
#include "chrono_sensor/filters/kernels.h"
namespace chrono {
namespace sensor {
class ChFilterRGBDHalf4ToImageHalf4 : public ChFilter {
  public:
    ChFilterRGBDHalf4ToImageHalf4(std::string name = "") : ChFilter(name) {}
    void Apply(Image& im) override {
        std::vector<float> to(im.f.size());
        host::launch(im.w * im.h, [&] { host::RGBDhalf4_to_Half4_kernel(im.f.data(), to.data(), im.w * im.h); });
        im.f = to;
    }
};
class ChFilterImageHalf4ToRGBA16 : public ChFilter {
  public:
    ChFilterImageHalf4ToRGBA16(std::string name = "") : ChFilter(name) {}
    void Apply(Image& im) override {
        im.u.resize(4 * im.w * im.h);
        host::launch(4 * im.w * im.h, [&] { host::cuda_image_half4_to_uint16_t4_kernel(im.f.data(), im.u.data(), 4 * im.w * im.h); });
    }
};
}  // namespace sensor
}  // namespace chrono
H
cat > "$tmp/main.cpp" <<'CPP'
#include <cstdio>
#include <functional>
#include "chrono_sensor/sensors/ChPhysCameraSensor.h"
namespace host {
std::minstd_rand engine;
Index blockDim{0}, blockIdx{0}, threadIdx{0};
float gaussian() {
    auto uniform = [] { return engine() / 2147483647.; };
    double radius = std::sqrt(-2 * std::log(uniform()));
    return float(radius * std::cos(2 * 3.14159265358979323846 * uniform()));
}
}  // namespace host
using namespace chrono;
using namespace chrono::sensor;
FILE* out;
const unsigned W = 16, H = 12;
std::vector<float> rgbd;

void Run(int id, bool flags[5], std::function<void(ChPhysCameraSensor&)> setup) {
    ChPhysCameraSensor cam(nullptr, 30.f, ChFrame<double>(), W, H, CameraLensModelType::PINHOLE, 1, false, false,
                           flags[0], flags[1], flags[2], flags[3], flags[4], Integrator::LEGACY, 1.f, false, flags[0]);
    setup(cam);
    // The parameters each filter holds, in the order of the filter slots.
    std::vector<std::vector<float>> values = {std::vector<float>(6), std::vector<float>(3), std::vector<float>(8),
                                              std::vector<float>(10), std::vector<float>(9)};
    float seed = 0;
    for (auto& f : cam.GetFilterList()) {
        if (f->Slot() < 0) continue;
        values[f->Slot()] = f->Values();
        if (auto noise = std::dynamic_pointer_cast<ChFilterPhysCameraNoise>(f)) seed = float(noise->m_FPN_seed);
    }
    fprintf(out, "1,%d", id);
    for (int i = 0; i < 5; i++) fprintf(out, ",%d", int(flags[i]));
    fprintf(out, ",%.17g,%.17g,%.17g,%zu,%.17g", cam.GetHFOV(), cam.m_window, cam.m_lag, cam.GetFilterList().size(), seed);
    for (auto& v : values)
        for (float x : v) fprintf(out, ",%.17g", x);
    fputc('\n', out);
    // Two rows of zeros after the image take the reads of the blur kernel past its last row.
    Image im{W, H, rgbd, {}};
    im.f.resize(4 * W * (H + 2), 0.f);
    try {
        auto filters = cam.GetFilterList();
        for (auto it = filters.begin(); it != filters.end(); ++it) {
            if (std::next(it) == filters.end()) {
                fprintf(out, "2,%d", id);
                for (unsigned i = 0; i < 4 * W * H; i++) fprintf(out, ",%.17g", im.f[i]);
                fputc('\n', out);
            }
            (*it)->Apply(im);
        }
    } catch (const std::exception&) {
        fprintf(out, "4,%d\n", id);
        return;
    }
    fprintf(out, "3,%d", id);
    for (auto v : im.u) fprintf(out, ",%u", unsigned(v));
    fputc('\n', out);
}

int main(int, char** argv) {
    out = fopen(argv[1], "w");
    host::engine.seed(77);
    fprintf(out, "0,%u,%u", W, H);
    for (unsigned i = 0; i < 4 * W * H; i++) {
        float v = float(host::engine() % 1000) / 1000;
        // Colors up to 1.2 and a few negative ones, distances from 0.3 m to 9.3 m and some zeros (no hit).
        float x = i % 4 < 3 ? (i % 37 == 5 ? -0.1f * v : 1.2f * v) : (i % 28 == 3 ? 0 : .3f + 9 * v);
        rgbd.push_back(x);
        fprintf(out, ",%.17g", x);
    }
    fputc('\n', out);
    // The control and model parameters of a bright scene, with every curve.
    auto bright = [](int crf, float gamma) {
        return [=](ChPhysCameraSensor& c) {
            c.SetCtrlParameters(1.8f, 0.02f, 0.8f, 0.05f, 2.f);
            PhysCameraGainParams g;
            g.defocus_gain = 1.f; g.defocus_bias = 0.5f; g.vignetting_gain = 0.8f; g.aggregator_gain = 5e5f;
            g.expsr2dv_gains = {0.002f, 0.0025f, 0.0015f}; g.expsr2dv_biases = {0.01f, -0.02f, 0.f};
            g.expsr2dv_gamma = gamma; g.expsr2dv_crf_type = crf;
            PhysCameraNoiseParams n;
            n.dark_currents = {5.f, 6.f, 7.f}; n.noise_gains = {0.1f, 0.2f, 0.3f}; n.STD_reads = {0.5f, 1.f, 1.5f};
            n.FPN_rng_seed = 4321;
            c.SetModelParameters(0.024f, 4e-6f, 1e3f, ChVector3f(0.4f, 0.55f, 0.3f), g, n);
        };
    };
    auto none = [](ChPhysCameraSensor&) {};
    bool off[5] = {0, 0, 0, 0, 0}, all[5] = {1, 1, 1, 1, 1};
    bool defocus[5] = {1, 0, 0, 0, 0}, vignette[5] = {0, 1, 0, 0, 0}, optics[5] = {1, 1, 1, 0, 0};
    bool electrons[5] = {0, 0, 1, 1, 0}, response[5] = {0, 0, 0, 0, 1};
    Run(0, off, none);           // conversions only: clamping of the colors to 0 and 1
    Run(1, defocus, none);       // constructor defaults
    Run(2, vignette, none);
    Run(3, all, none);           // every filter with the defaults: saturated
    Run(4, all, bright(2, 1));   // linear response
    Run(5, all, bright(0, 1.4f));
    Run(6, all, bright(1, 1));
    Run(7, optics, bright(2, 1));
    Run(8, electrons, bright(2, 1));
    Run(9, response, bright(1, 1));
    Run(10, off, bright(2, 1));  // setters on a sensor without filters
    Run(11, all, bright(3, 1));  // an invalid response curve
    // Control parameters after the model parameters.
    Run(12, all, [&](ChPhysCameraSensor& c) {
        bright(2, 1)(c);
        c.SetCtrlParameters(2.8f, 0.01f, 1.6f, 0.035f, 0.9f);
    });
    fclose(out);
}
CPP
"$compiler" -std=c++17 -O1 -ffp-contract=off -fno-strict-aliasing -I"$tmp/fake" -I"$tmp" -I"$fake/filters" \
    -I"$root/src" -I"$build" -I"$eigen" "$tmp/main.cpp" "$sensor/sensors/ChPhysCameraSensor.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/main"
"$tmp/main" "$out/phys-camera.csv"
