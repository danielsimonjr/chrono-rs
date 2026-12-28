#!/usr/bin/env bash
# Usage: bash src/tests/rust/sensor-graph.sh BUILD OUT (shared Chrono_core)
# Compile the actual filters, sensors and ChFilter::Initialize methods of the OptiX build of chrono_sensor for the
# host: the CUDA, OptiX and NPP headers are replaced by declarations whose memory calls use the C heap, the kernels are
# left unresolved (Initialize launches none) and ChSensorManager::GetDeterministicSeed returns 0. For each sensor class,
# filter and input buffer, Initialize runs in a child process. Headerless rows of OUT/cpp.csv:
#   class,filter,input,result
#     class   0 GPS, 1 accelerometer, 2 gyroscope, 3 magnetometer, 4 tachometer, 5 camera, 6 physics-based camera,
#             7 depth, 8 normal, 9 segmentation, 10 lidar, 11 radar
#     filter  0-34 in the order of rust/src/sensor/base.rs FilterKind::NAMED; 100 + buffer kind for ChFilterXAccess
#     input   0-17 in the order of BufferKind::ALL (R8 ... Tachometer), 18 none
#     result  the output buffer kind, -1 null buffer, -2 incompatible buffer type, -3 incompatible sensor type,
#             -4 another exception followed by its text (; for a comma, \n for a line break), -5 crash, -6 no buffer
# and OUT/defaults.csv, OUT/names.csv, OUT/settings.csv, OUT/access.csv and OUT/window.csv (see the end).
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
sensor=$root/src/chrono_sensor
stub=$out/stub
mkdir -p "$stub/chrono_sensor" "$out/obj"
printf '#include "chrono/ChConfig.h"\n#define CHRONO_HAS_OPTIX\n' > "$stub/chrono_sensor/ChConfigSensor.h"
for h in cuda.h cuda_runtime.h cuda_runtime_api.h; do printf '#pragma once\n#include "host_cuda.h"\n' > "$stub/$h"; done
printf '#pragma once\n#include "optix_types.h"\n' > "$stub/optix.h"
printf '#pragma once\n#include "host_cuda.h"\ntypedef struct curandGenerator_st* curandGenerator_t;\n' > "$stub/curand.h"
for h in nvrtc.h device_types.h; do echo '// no declarations needed' > "$stub/$h"; done
cat > "$stub/host_cuda.h" <<'H'
// Host stand-ins of the CUDA runtime calls that the filter Initialize methods make: memory comes from the C heap.
#pragma once
#include <cstddef>
#include <cstdlib>
#include <cstring>
#include "vector_types.h"
typedef unsigned long long CUdeviceptr;
typedef struct CUstream_st* CUstream;
typedef CUstream cudaStream_t;
typedef struct CUevent_st* cudaEvent_t;
enum cudaError_t { cudaSuccess = 0 };
typedef cudaError_t cudaError;
typedef cudaError_t CUresult;
#define CUDA_SUCCESS cudaSuccess
enum cudaMemcpyKind { cudaMemcpyHostToHost, cudaMemcpyHostToDevice, cudaMemcpyDeviceToHost, cudaMemcpyDeviceToDevice, cudaMemcpyDefault };
#define cudaHostAllocDefault 0u
inline const char* cudaGetErrorString(cudaError_t) { return ""; }
inline const char* cudaGetErrorName(cudaError_t) { return ""; }
inline cudaError_t cudaGetLastError() { return cudaSuccess; }
inline cudaError_t cudaMalloc(void** p, size_t n) { *p = std::calloc(n ? n : 1, 1); return cudaSuccess; }
template <class T> cudaError_t cudaMalloc(T** p, size_t n) { return cudaMalloc(reinterpret_cast<void**>(p), n); }
inline cudaError_t cudaMallocHost(void** p, size_t n) { return cudaMalloc(p, n); }
template <class T> cudaError_t cudaMallocHost(T** p, size_t n) { return cudaMalloc(reinterpret_cast<void**>(p), n); }
inline cudaError_t cudaHostAlloc(void** p, size_t n, unsigned) { return cudaMalloc(p, n); }
template <class T> cudaError_t cudaHostAlloc(T** p, size_t n, unsigned) { return cudaMalloc(reinterpret_cast<void**>(p), n); }
inline cudaError_t cudaFree(void* p) { std::free(p); return cudaSuccess; }
inline cudaError_t cudaFreeHost(void* p) { std::free(p); return cudaSuccess; }
inline cudaError_t cudaMemset(void* p, int v, size_t n) { std::memset(p, v, n); return cudaSuccess; }
inline cudaError_t cudaMemsetAsync(void* p, int v, size_t n, cudaStream_t = nullptr) { std::memset(p, v, n); return cudaSuccess; }
inline cudaError_t cudaMemcpy(void* d, const void* s, size_t n, cudaMemcpyKind) { std::memcpy(d, s, n); return cudaSuccess; }
inline cudaError_t cudaMemcpyAsync(void* d, const void* s, size_t n, cudaMemcpyKind, cudaStream_t = nullptr) { std::memcpy(d, s, n); return cudaSuccess; }
inline cudaError_t cudaStreamSynchronize(cudaStream_t) { return cudaSuccess; }
inline cudaError_t cudaDeviceSynchronize() { return cudaSuccess; }
inline cudaError_t cudaStreamCreate(cudaStream_t* s) { *s = nullptr; return cudaSuccess; }
inline cudaError_t cudaStreamDestroy(cudaStream_t) { return cudaSuccess; }
inline cudaError_t cudaSetDevice(int) { return cudaSuccess; }
typedef unsigned long long cudaTextureObject_t;
typedef struct cudaArray* cudaArray_t;
#define __align__(n) alignas(n)
H
cat > "$stub/optix_types.h" <<'H'
// Host stand-ins of the OptiX handle types: opaque pointers and plain structs.
#pragma once
#include "host_cuda.h"
typedef unsigned long long OptixTraversableHandle;
typedef unsigned int OptixVisibilityMask;
typedef struct OptixDeviceContext_t* OptixDeviceContext;
typedef struct OptixModule_t* OptixModule;
typedef struct OptixPipeline_t* OptixPipeline;
typedef struct OptixProgramGroup_t* OptixProgramGroup;
typedef struct OptixDenoiser_t* OptixDenoiser;
struct OptixModuleCompileOptions {};
struct OptixPipelineCompileOptions {};
struct OptixPipelineLinkOptions {};
struct OptixProgramGroupOptions {};
struct OptixProgramGroupDesc {};
struct OptixShaderBindingTable { CUdeviceptr raygenRecord, missRecordBase, hitgroupRecordBase; unsigned missRecordStrideInBytes, missRecordCount, hitgroupRecordStrideInBytes, hitgroupRecordCount; };
enum OptixProgramGroupKind { OPTIX_PROGRAM_GROUP_KIND_RAYGEN };
struct OptixImage2D { CUdeviceptr data; unsigned width, height, rowStrideInBytes, pixelStrideInBytes; int format; };
struct OptixDenoiserParams {};
struct OptixDenoiserSizes {};
struct OptixDenoiserGuideLayer { OptixImage2D albedo, normal, flow; };
struct OptixDenoiserLayer { OptixImage2D input, previousOutput, output; };
enum { OPTIX_RAY_FLAG_NONE = 0, OPTIX_RAY_FLAG_TERMINATE_ON_FIRST_HIT = 4 };
#define OPTIX_SBT_RECORD_HEADER_SIZE 32
#define OPTIX_SBT_RECORD_ALIGNMENT 16
struct OptixInstance { float transform[12]; unsigned instanceId, sbtOffset, visibilityMask, flags; OptixTraversableHandle traversableHandle; };
struct OptixMatrixMotionTransform { OptixTraversableHandle child; float transform[2][12]; };
H
cat > "$stub/npp.h" <<'H'
// Host stand-ins of the NPP resize call; Initialize only builds the contexts.
#pragma once
#include "host_cuda.h"
typedef unsigned char Npp8u;
typedef int NppStatus;
struct NppiSize { int width, height; };
struct NppiRect { int x, y, width, height; };
struct NppStreamContext { cudaStream_t hStream; int nCudaDeviceId; };
enum { NPPI_INTER_LINEAR = 1 };
inline NppStatus nppiResize_8u_C4R_Ctx(const Npp8u*, int, NppiSize, NppiRect, Npp8u*, int, NppiSize, NppiRect, int, NppStreamContext) { return 0; }
inline NppStatus nppiResize_8u_C1R_Ctx(const Npp8u*, int, NppiSize, NppiRect, Npp8u*, int, NppiSize, NppiRect, int, NppStreamContext) { return 0; }
H
cat > "$out/hooks.cpp" <<'CPP'
// Definitions of the calls that the filter Initialize methods make into code outside the filters: the seed of
// ChSensorManager (the graph does not depend on it), the curand set-up kernel and the PNG writer flag.
#include "chrono_sensor/ChSensorManager.h"
#include "chrono_sensor/cuda/curand_utils.cuh"
#include "chrono_thirdparty/stb/stb_image_write.h"
namespace chrono {
namespace sensor {
unsigned long long ChSensorManager::GetDeterministicSeed(const std::shared_ptr<ChSensor>&, RngUsage, unsigned int) {
    return 0;
}
}  // namespace sensor
}  // namespace chrono
namespace chrono { namespace sensor { void init_cuda_rng(unsigned long long, curandState_t*, unsigned int) {} } }
void stbi_flip_vertically_on_write(int) {}
CPP
cat > "$out/graph.cpp" <<'CPP'
// For each sensor class, filter and input buffer: the output buffer of Initialize or the error it raises.
#include <sys/wait.h>
#include <unistd.h>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <typeinfo>
#include <vector>
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono_sensor/filters/ChFilterAccess.h"
#include "chrono_sensor/filters/ChFilterCameraExposure.h"
#include "chrono_sensor/filters/ChFilterCameraNoise.h"
#include "chrono_sensor/filters/ChFilterGPSUpdate.h"
#include "chrono_sensor/filters/ChFilterGrayscale.h"
#include "chrono_sensor/filters/ChFilterIMUUpdate.h"
#include "chrono_sensor/filters/ChFilterImageOps.h"
#include "chrono_sensor/filters/ChFilterLidarIntensityClip.h"
#include "chrono_sensor/filters/ChFilterLidarNoise.h"
#include "chrono_sensor/filters/ChFilterLidarReduce.h"
#include "chrono_sensor/filters/ChFilterPCfromDepth.h"
#include "chrono_sensor/filters/ChFilterPhysCameraAggregator.h"
#include "chrono_sensor/filters/ChFilterPhysCameraDefocusBlur.h"
#include "chrono_sensor/filters/ChFilterPhysCameraExpsrToDV.h"
#include "chrono_sensor/filters/ChFilterPhysCameraNoise.h"
#include "chrono_sensor/filters/ChFilterPhysCameraVignetting.h"
#include "chrono_sensor/filters/ChFilterRadarProcess.h"
#include "chrono_sensor/filters/ChFilterRadarSavePC.h"
#include "chrono_sensor/filters/ChFilterRadarVisualizeCluster.h"
#include "chrono_sensor/filters/ChFilterRadarXYZReturn.h"
#include "chrono_sensor/filters/ChFilterRadarXYZVisualize.h"
#include "chrono_sensor/filters/ChFilterSave.h"
#include "chrono_sensor/filters/ChFilterSavePtCloud.h"
#include "chrono_sensor/filters/ChFilterTachometerUpdate.h"
#include "chrono_sensor/filters/ChFilterVisualize.h"
#include "chrono_sensor/filters/ChFilterVisualizePointCloud.h"
#include "chrono_sensor/sensors/ChCameraSensor.h"
#include "chrono_sensor/sensors/ChDepthCamera.h"
#include "chrono_sensor/sensors/ChGPSSensor.h"
#include "chrono_sensor/sensors/ChIMUSensor.h"
#include "chrono_sensor/sensors/ChLidarSensor.h"
#include "chrono_sensor/sensors/ChNormalCamera.h"
#include "chrono_sensor/sensors/ChPhysCameraSensor.h"
#include "chrono_sensor/sensors/ChRadarSensor.h"
#include "chrono_sensor/sensors/ChSegmentationCamera.h"
#include "chrono_sensor/sensors/ChTachometerSensor.h"

using namespace chrono;
using namespace chrono::sensor;
using Buf = std::shared_ptr<SensorBuffer>;

// The buffer kinds of rust/src/sensor/base.rs BufferKind, in order.
template <class T> Buf image() {
    auto b = chrono_types::make_shared<T>();
    b->Width = 4;
    b->Height = 2;
    return b;
}
static std::vector<std::function<Buf()>> makers = {
    image<SensorDeviceR8Buffer>, image<SensorDeviceRGBA8Buffer>, image<SensorDeviceRGBA16Buffer>,
    image<SensorDeviceRGBDHalf4Buffer>, image<SensorDeviceHalf4Buffer>, image<SensorDeviceSemanticBuffer>,
    image<SensorDeviceDepthBuffer>, image<SensorDeviceFloat4Buffer>, image<SensorDeviceNormalBuffer>,
    image<SensorDeviceDIBuffer>, image<SensorDeviceXYZIBuffer>, image<SensorDeviceRadarBuffer>,
    image<SensorDeviceRadarXYZBuffer>, image<SensorHostAccelBuffer>, image<SensorHostGyroBuffer>,
    image<SensorHostMagnetBuffer>, image<SensorHostGPSBuffer>, image<SensorHostTachometerBuffer>};
static int kind_of(const Buf& b) {
    if (!b)
        return -6;
    const std::type_info& t = typeid(*b);
    for (size_t i = 0; i < makers.size(); i++)
        if (t == typeid(*makers[i]()))
            return (int)i;
    return 18;
}

static std::shared_ptr<ChSensor> make_sensor(int c) {
    static ChSystemNSC sys;
    auto body = chrono_types::make_shared<ChBody>();
    sys.AddBody(body);
    ChFrame<double> f;
    auto noise = chrono_types::make_shared<ChNoiseNone>();
    ChVector3d ref(-89.4, 43.07, 260.0);
    switch (c) {
        case 0: return chrono_types::make_shared<ChGPSSensor>(body, 10.f, f, ref, noise);
        case 1: return chrono_types::make_shared<ChAccelerometerSensor>(body, 10.f, f, noise);
        case 2: return chrono_types::make_shared<ChGyroscopeSensor>(body, 10.f, f, noise);
        case 3: return chrono_types::make_shared<ChMagnetometerSensor>(body, 10.f, f, noise, ref);
        case 4: return chrono_types::make_shared<ChTachometerSensor>(body, 10.f, f, ChTachometerSensor::Axis::Z);
        case 5: return chrono_types::make_shared<ChCameraSensor>(body, 10.f, f, 4, 2, 1.f);
        case 6: return chrono_types::make_shared<ChPhysCameraSensor>(body, 10.f, f, 4, 2);
        case 7: return chrono_types::make_shared<ChDepthCamera>(body, 10.f, f, 4, 2, 1.f);
        case 8: return chrono_types::make_shared<ChNormalCamera>(body, 10.f, f, 4, 2, 1.f);
        case 9: return chrono_types::make_shared<ChSegmentationCamera>(body, 10.f, f, 4, 2, 1.f);
        case 10: return chrono_types::make_shared<ChLidarSensor>(body, 10.f, f, 4, 2, 1.f, 0.2f, -0.2f, 50.f);
        default: return chrono_types::make_shared<ChRadarSensor>(body, 10.f, f, 4, 2, 1.f, 0.5f, 50.f);
    }
}

// The filters of rust/src/sensor/base.rs FilterKind in the order of createSensorManager filters, then the
// access filters (100 + buffer kind).
static std::shared_ptr<ChFilter> make_filter(int k) {
    auto noise = chrono_types::make_shared<ChNoiseNone>();
    ChVector3d ref(-89.4, 43.07, 260.0);
    ChVector3f one(1.f, 1.f, 1.f);
    switch (k) {
        case 0: return chrono_types::make_shared<ChFilterGPSUpdate>(ref, noise);
        case 1: return chrono_types::make_shared<ChFilterAccelerometerUpdate>(noise);
        case 2: return chrono_types::make_shared<ChFilterGyroscopeUpdate>(noise);
        case 3: return chrono_types::make_shared<ChFilterMagnetometerUpdate>(noise, ref);
        case 4: return chrono_types::make_shared<ChFilterTachometerUpdate>();
        case 5: return chrono_types::make_shared<ChFilterGrayscale>();
        case 6: return chrono_types::make_shared<ChFilterCameraExposureCorrect>(1.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.1f);
        case 7: return chrono_types::make_shared<ChFilterCameraNoiseConstNormal>(0.f, 0.01f);
        case 8: return chrono_types::make_shared<ChFilterCameraNoisePixDep>(0.01f, 0.01f);
        case 9: return chrono_types::make_shared<ChFilterImageHalf4ToRGBA8>();
        case 10: return chrono_types::make_shared<ChFilterRGBDHalf4ToImageHalf4>();
        case 11: return chrono_types::make_shared<ChFilterRGBDHalf4ToR8>();
        case 12: return chrono_types::make_shared<ChFilterImageHalf4ToRGBA16>();
        case 13: return chrono_types::make_shared<ChFilterDepthToRGBA8>();
        case 14: return chrono_types::make_shared<ChFilterNormalToRGBA8>();
        case 15: return chrono_types::make_shared<ChFilterImageResize>(2, 1);
        case 16: return chrono_types::make_shared<ChFilterImgAlias>(2);
        case 17: return chrono_types::make_shared<ChFilterLidarIntensityClip>(0.1f, 0.f);
        case 18: return chrono_types::make_shared<ChFilterLidarNoiseXYZI>(0.01f, 0.001f, 0.001f, 0.01f);
        case 19: return chrono_types::make_shared<ChFilterLidarReduce>(LidarReturnMode::MEAN_RETURN, 1);
        case 20: return chrono_types::make_shared<ChFilterPCfromDepth>();
        case 21: return chrono_types::make_shared<ChFilterPhysCameraAggregator>(2.f, 0.1f, 1e-6f, 1.f, one, 1.f);
        case 22: return chrono_types::make_shared<ChFilterPhysCameraDefocusBlur>(0.01f, 1.f, 2.f, 1e-6f, 1.f, 0.f);
        case 23: return chrono_types::make_shared<ChFilterPhysCameraExpsrToDV>(100.f, one, one, 1.f);
        case 24: return chrono_types::make_shared<ChFilterPhysCameraNoise>(0.1f, one, one, one, 7u);
        case 25: return chrono_types::make_shared<ChFilterPhysCameraVignetting>(0.01f, 0.01f, 1.f);
        case 26: return chrono_types::make_shared<ChFilterRadarProcess>();
        case 27: return chrono_types::make_shared<ChFilterRadarSavePC>("");
        case 28: return chrono_types::make_shared<ChFilterRadarXYZReturn>();
        case 29: return chrono_types::make_shared<ChFilterRadarVisualizeCluster>(4, 2, 1.f);
        case 30: return chrono_types::make_shared<ChFilterRadarXYZVisualize>(4, 2, 1.f);
        case 31: return chrono_types::make_shared<ChFilterSave>("");
        case 32: return chrono_types::make_shared<ChFilterSavePtCloud>("");
        case 33: return chrono_types::make_shared<ChFilterVisualize>(4, 2);
        case 34: return chrono_types::make_shared<ChFilterVisualizePointCloud>(4, 2, 1.f);
        case 100: return chrono_types::make_shared<ChFilterR8Access>();
        case 101: return chrono_types::make_shared<ChFilterRGBA8Access>();
        case 102: return chrono_types::make_shared<ChFilterRGBA16Access>();
        case 103: return chrono_types::make_shared<ChFilterRGBDHalf4Access>();
        case 105: return chrono_types::make_shared<ChFilterSemanticAccess>();
        case 106: return chrono_types::make_shared<ChFilterDepthAccess>();
        case 108: return chrono_types::make_shared<ChFilterNormalAccess>();
        case 109: return chrono_types::make_shared<ChFilterDIAccess>();
        case 110: return chrono_types::make_shared<ChFilterXYZIAccess>();
        case 111: return chrono_types::make_shared<ChFilterRadarAccess>();
        case 112: return chrono_types::make_shared<ChFilterRadarXYZAccess>();
        case 113: return chrono_types::make_shared<ChFilterAccelAccess>();
        case 114: return chrono_types::make_shared<ChFilterGyroAccess>();
        case 115: return chrono_types::make_shared<ChFilterMagnetAccess>();
        case 116: return chrono_types::make_shared<ChFilterGPSAccess>();
        case 117: return chrono_types::make_shared<ChFilterTachometerAccess>();
        default: return nullptr;
    }
}

// Result codes: 0-17 the output buffer kind, 18 another buffer type, -1 null buffer error, -2 buffer type
// mismatch, -3 sensor type mismatch, -4 another exception (its text follows), -5 crash, -6 no output buffer.
static void run(int c, int k, int in) {
    std::fflush(stdout);
    int fd[2];
    if (pipe(fd) != 0)
        throw std::runtime_error("pipe");
    pid_t pid = getenv("GRAPH_DEBUG") ? 0 : fork();
    if (pid == 0) {
        close(fd[0]);
        std::string row;
        try {
            auto sensor = make_sensor(c);
            sensor->SetName("S");
            auto filter = make_filter(k);
            filter->Name() = "F";
            Buf b = in < 18 ? makers[in]() : nullptr;
            filter->Initialize(sensor, b);
            row = std::to_string(kind_of(b));
        } catch (std::exception& e) {
            std::string m = e.what();
            if (m == "Invalid filter graph on sensor [S]. Filter [F] cannot be supplied a null input buffer.")
                row = "-1";
            else if (m == "Invalid filter graph on sensor [S]. Filter [F] has incompatible input buffer type.")
                row = "-2";
            else if (m == "Invalid filter graph on sensor [S]. Filter [F] was applied to incompatible sensor type.")
                row = "-3";
            else {
                std::string text;
                for (char ch : m)
                    text += ch == ',' ? std::string(";") : ch == '\n' ? std::string("\\n") : std::string(1, ch);
                row = "-4," + text;
            }
        }
        if (write(fd[1], row.data(), row.size()) < 0)
            _exit(2);
        _exit(0);
    }
    close(fd[1]);
    char text[512];
    ssize_t n = read(fd[0], text, sizeof(text) - 1);
    close(fd[0]);
    int status = 0;
    waitpid(pid, &status, 0);
    std::string row = n > 0 ? std::string(text, n) : "-5";
    std::printf("%d,%d,%d,%s\n", c, k, in, row.c_str());
}

int main(int argc, char** argv) {
    if (argc == 4) {
        run(std::atoi(argv[1]), std::atoi(argv[2]), std::atoi(argv[3]));
        return 0;
    }
    std::vector<int> filters;
    for (int k = 0; k <= 34; k++)
        filters.push_back(k);
    for (int k = 100; k <= 117; k++)
        if (k != 104 && k != 107)
            filters.push_back(k);
    if (argc == 2) {
        std::FILE* file = std::fopen(argv[1], "w");
        for (int k : filters)
            std::fprintf(file, "%d,%s\n", k, make_filter(k)->Name().c_str());
        return std::fclose(file);
    }
    for (int c = 0; c < 12; c++)
        for (int k : filters)
            for (int in = 0; in <= 18; in++)
                run(c, k, in);
}
CPP
flags=(-std=c++17 -O0 -w -I"$stub" -I"$root/src/tests/rust/optix-host" -I"$root/src" -I"$build" -I"$eigen"
       -I"$root/src/chrono_thirdparty/yaml-cpp/include")
sources=("$sensor"/filters/*.cpp "$out/hooks.cpp" "$sensor"/utils/ChGPSUtils.cpp)
for s in ChSensor ChOptixSensor ChCameraSensor ChPhysCameraSensor ChDepthCamera ChNormalCamera ChSegmentationCamera \
    ChLidarSensor ChRadarSensor ChGPSSensor ChIMUSensor ChTachometerSensor ChNoiseModel; do
    sources+=("$sensor/sensors/$s.cpp")
done
for f in "${sources[@]}"; do
    # One compiler for each processor: a source takes about 400 MB.
    while [ "$(jobs -rp | wc -l)" -ge "$(nproc)" ]; do wait -n; done
    "$compiler" "${flags[@]}" -DCH_API_COMPILE_SENSOR -c "$f" -o "$out/obj/$(basename "$f" .cpp).o" &
done
wait
"$compiler" "${flags[@]}" "$out/graph.cpp" "$out"/obj/*.o -L"$build/lib" -lChrono_core \
    -no-pie -Wl,--unresolved-symbols=ignore-all -Wl,-rpath,"$build/lib" -o "$out/graph"
"$out/graph" > "$out/cpp.csv"
# The names that the constructors give without a name argument. Rows of OUT/defaults.csv: filter,name.
"$out/graph" "$out/defaults.csv"
# The enum names of ChSensorUtils for every ordinal and two beyond. Rows of OUT/names.csv: kind,ordinal,name with
# kind 0 CameraLensModelType, 1 CameraNoiseModelType, 2 LightType, 3 LidarReturnMode, 4 LidarNoiseModelType.
cat > "$out/names.cpp" <<'CPP'
#include <cstdio>
#include "chrono_sensor/utils/ChSensorUtils.h"
using namespace chrono::sensor;
int main() {
    for (int i = 0; i < 5; i++)
        std::printf("0,%d,%s\n", i, CameraLensModelTypeAsString(static_cast<CameraLensModelType>(i)).c_str());
    for (int i = 0; i < 5; i++)
        std::printf("1,%d,%s\n", i, CameraNoiseModelTypeAsString(static_cast<CameraNoiseModelType>(i)).c_str());
    for (int i = 0; i < 9; i++)
        std::printf("2,%d,%s\n", i, LightTypeAsString(static_cast<LightType>(i)).c_str());
    for (int i = 0; i < 7; i++)
        std::printf("3,%d,%s\n", i, LidarReturnModeAsString(static_cast<LidarReturnMode>(i)).c_str());
    for (int i = 0; i < 4; i++)
        std::printf("4,%d,%s\n", i, LidarNoiseModelTypeAsString(static_cast<LidarNoiseModelType>(i)).c_str());
}
CPP
"$compiler" "${flags[@]}" -DCH_API_COMPILE_SENSOR "$out/names.cpp" "$sensor/utils/ChSensorUtils.cpp" -ldl -o "$out/names"
"$out/names" > "$out/names.csv"
# The state of the ray-traced sensors after their constructors and setters. Rows of OUT/settings.csv:
#   class,case,step,width,height,rate,lag,window,filters,values...    width and height of ChOptixSensor (the rays), the
#                                                                     class:name of the filters of the constructor joined
#                                                                     with ; (this build keeps an empty default name)
#   camera values   hFOV,lens,a0-a8,k1-k3,denoiser,GI,integrator,gamma,sample factor,fog,intrinsic matrix (9)
#   physics-based   the camera values, then f-number,exposure time,ISO,focal length,focus distance,sensor width,pixel
#                   size,light,defocus gain,defocus bias,vignetting gain,aggregator gain,response gains (3),biases (3),
#                   gamma,curve,dark currents (3),noise gains (3),read noises (3),seed
#   depth           hFOV,lens,a0-a8,maximum depth; normal and segmentation without the depth
#   lidar           hFOV,max angle,min angle,max distance,clip near,shape,radius,horizontal and vertical divergence,
#                   return mode,dual flag
#   radar           hFOV,vFOV,max distance,clip near,translational velocity (3),angular velocity (3)
#   Vulkan camera   (class 12, width and height of ChVulkanSensor) hFOV,gamma,sample factor
# Case 9 of the camera inverts random radial coefficients.
cat > "$out/settings.cpp" <<'CPP'
#include <cxxabi.h>
#include <cstdio>
#include <random>
#include <typeinfo>
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono_sensor/filters/ChFilterAccess.h"
#include "chrono_sensor/sensors/ChCameraSensor.h"
#include "chrono_sensor/sensors/ChDepthCamera.h"
#include "chrono_sensor/sensors/ChLidarSensor.h"
#include "chrono_sensor/sensors/ChNormalCamera.h"
#include "chrono_sensor/sensors/ChPhysCameraSensor.h"
#include "chrono_sensor/sensors/ChRadarSensor.h"
#include "chrono_sensor/sensors/ChSegmentationCamera.h"
#include "chrono_sensor/sensors/ChVulkanCameraSensor.h"
using namespace chrono;
using namespace chrono::sensor;
using Lens = CameraLensModelType;
static void put(double v) { std::printf(",%.17g", v); }
template <class V> static void put3(const V& v) { put(v.x()); put(v.y()); put(v.z()); }
static void lens(const LensParams& p) {
    for (float a : {p.a0, p.a1, p.a2, p.a3, p.a4, p.a5, p.a6, p.a7, p.a8}) put(a);
}
static std::string kind(ChFilter& f) {
    if (dynamic_cast<ChFilterDepthAccess*>(&f)) return "Depth";
    if (dynamic_cast<ChFilterNormalAccess*>(&f)) return "Normal";
    int status = 0;
    char* full = abi::__cxa_demangle(typeid(f).name(), nullptr, nullptr, &status);
    std::string name = full;
    std::free(full);
    return name.substr(name.rfind(':') + 1);
}
template <class S> static void base(int c, int n, int step, S& s) {
    std::printf("%d,%d,%d,%u,%u,%.17g,%.17g,%.17g,", c, n, step, s.GetWidth(), s.GetHeight(), s.GetUpdateRate(),
                s.GetLag(), s.GetCollectionWindow());
    const char* sep = "";
    for (auto& f : s.GetFilterList()) {
        std::printf("%s%s:%s", sep, kind(*f).c_str(), f->Name().c_str());
        sep = ";";
    }
}
template <class C> static void camera_values(C& s) {
    put(s.GetHFOV());
    put((int)s.GetLensModelType());
    lens(s.GetLensParameters());
    put3(s.GetCameraDistortionCoefficients());
    put(s.GetUseDenoiser());
    put(s.GetUseGI());
    put((int)s.GetIntegrator());
    put(s.GetGamma());
    put(s.GetSampleFactor());
    put(s.GetUseFog());
    auto k = s.GetCameraIntrinsicMatrix();
    for (int i = 0; i < 9; i++) put(k(i / 3, i % 3));
}
static void show(int n, int step, ChCameraSensor& s) {
    base(5, n, step, s);
    camera_values(s);
    std::puts("");
}
static void show(int n, int step, ChPhysCameraSensor& s) {
    base(6, n, step, s);
    camera_values(s);
    for (float v : {s.GetApertureNum(), s.GetExpsrTime(), s.GetISO(), s.GetFocalLength(), s.GetFocusDistance(),
                    s.GetSensorWidth(), s.GetPixelSize(), s.GetMaxSceneLightAmount()}) put(v);
    auto g = s.GetGainParams();
    for (float v : {g.defocus_gain, g.defocus_bias, g.vignetting_gain, g.aggregator_gain, g.expsr2dv_gains.x,
                    g.expsr2dv_gains.y, g.expsr2dv_gains.z, g.expsr2dv_biases.x, g.expsr2dv_biases.y,
                    g.expsr2dv_biases.z, g.expsr2dv_gamma}) put(v);
    put(g.expsr2dv_crf_type);
    auto m = s.GetNoiseParams();
    for (auto v : {m.dark_currents, m.noise_gains, m.STD_reads}) { put(v.x); put(v.y); put(v.z); }
    put(m.FPN_rng_seed);
    std::puts("");
}
static void show(int n, int step, ChDepthCamera& s) {
    base(7, n, step, s);
    put(s.GetHFOV()); put((int)s.GetLensModelType()); lens(s.GetLensParameters()); put(s.GetMaxDepth());
    std::puts("");
}
template <class C> static void show_plain(int c, int n, int step, C& s) {
    base(c, n, step, s);
    put(s.GetHFOV()); put((int)s.GetLensModelType()); lens(s.GetLensParameters());
    std::puts("");
}
static void show(int n, int step, ChLidarSensor& s) {
    base(10, n, step, s);
    for (float v : {s.GetHFOV(), s.GetMaxVertAngle(), s.GetMinVertAngle(), s.GetMaxDistance(), s.GetClipNear()}) put(v);
    put((int)s.GetBeamShape()); put(s.GetSampleRadius()); put(s.GetHorizDivAngle()); put(s.GetVertDivAngle());
    put((int)s.GetReturnMode()); put(s.DualReturnFlag());
    std::puts("");
}
static void show(int n, int step, ChRadarSensor& s) {
    base(11, n, step, s);
    for (float v : {s.GetHFOV(), s.GetVFOV(), s.GetMaxDistance(), s.GetClipNear()}) put(v);
    put3(s.GetTranslationalVelocity()); put3(s.GetAngularVelocity());
    std::puts("");
}
static void show(int n, int step, ChVulkanCameraSensor& s) {
    base(12, n, step, s);
    put(s.GetHFOV()); put(s.GetGamma()); put(s.GetSampleFactor());
    std::puts("");
}
int main() {
    ChSystemNSC sys;  // the constructors read its time
    auto b = chrono_types::make_shared<ChBody>();
    sys.AddBody(b);
    b->SetRot(QuatFromAngleX(0.4) * QuatFromAngleZ(-1.1));
    b->SetPosDt(ChVector3d(1.5, -2.25, 0.125));
    b->SetAngVelParent(ChVector3d(0.5, -0.75, 2));
    ChFrame<double> f;
    const ChVector3f k(0.08f, -0.02f, 0.004f);
    {
        ChCameraSensor a(b, 30.f, f, 64, 48, 1.408f);
        show(0, 0, a);
        ChCameraSensor s(b, 12.5f, f, 80, 45, 0.9f, 3, Lens::FOV_LENS, true, true, Integrator::PATH, 1.5f, true);
        show(1, 0, s);
        s.SetRadialLensParameters(k); show(1, 1, s);  // the lens type stays
        s.SetLensModelType(Lens::RADIAL); show(1, 2, s);
        s.SetGamma(2.4f); show(1, 3, s);
        s.SetSampleFactor(2); show(1, 4, s);
        s.SetUseFog(false); show(1, 5, s);
        s.SetLensModelType(Lens::PINHOLE); show(1, 6, s);  // the coefficients stay
        ChCameraSensor r(b, 10.f, f, 4, 3, 1.f);
        std::minstd_rand e(7);
        std::uniform_real_distribution<float> u(-1.f, 1.f);
        for (int i = 0; i < 60; i++) {
            float x = u(e), y = u(e), z = u(e);
            float scale = i % 3 == 0 ? 1.f : i % 3 == 1 ? 0.1f : 0.01f;
            r.SetRadialLensParameters(ChVector3f(scale * x, scale * y, scale * z));
            show(9, i, r);
        }
    }
    {
        ChPhysCameraSensor a(b, 20.f, f, 64, 48);
        show(0, 0, a);
        ChPhysCameraSensor s(b, 4.f, f, 80, 45, Lens::RADIAL, 2, true, true, true, true, true, true, true,
                             Integrator::PATH, 1.25f, true, true);
        show(1, 0, s);
        s.SetRadialLensParameters(k); show(1, 1, s);
        s.SetCtrlParameters(2.8f, 0.01f, 400.f, 0.02f, 5.f); show(1, 2, s);
        PhysCameraGainParams g = {};
        g.defocus_gain = 3.f; g.defocus_bias = 0.5f; g.vignetting_gain = 1.5f; g.aggregator_gain = 2e7f;
        g.expsr2dv_gamma = 0.8f; g.expsr2dv_crf_type = 0;
        g.expsr2dv_gains = {1.f, 1.5f, 2.f}; g.expsr2dv_biases = {0.1f, 0.2f, 0.3f};
        PhysCameraNoiseParams m = {};
        m.dark_currents = {1.f, 2.f, 3.f}; m.noise_gains = {0.1f, 0.2f, 0.3f}; m.STD_reads = {0.5f, 0.6f, 0.7f};
        m.FPN_rng_seed = 99;
        s.SetModelParameters(0.02f, 4e-6f, 300.f, ChVector3f(0.5f, 0.6f, 0.7f), g, m); show(1, 3, s);
        s.SetCtrlParameters(1.4f, 1.f, 100.f, 0.03f, 2.f); show(1, 4, s);  // the window is one period at most
        // Every filter switch alone, for the filter list.
        for (int i = 0; i < 5; i++) {
            ChPhysCameraSensor one(b, 10.f, f, 8, 6, Lens::FOV_LENS, 1, false, false, i == 0, i == 1, i == 2, i == 3,
                                   i == 4);
            show(2 + i, 0, one);
        }
    }
    {
        ChDepthCamera a(b, 30.f, f, 64, 48, 1.408f);
        show(0, 0, a);
        ChDepthCamera s(b, 5.f, f, 40, 30, 0.9f, 25.f, Lens::RADIAL);
        show(1, 0, s);
        s.SetRadialLensParameters(k); show(1, 1, s);
        s.SetMaxDepth(12.5f); show(1, 2, s);
    }
    {
        ChNormalCamera a(b, 30.f, f, 64, 48, 1.408f);
        show_plain(8, 0, 0, a);
        ChNormalCamera s(b, 5.f, f, 40, 30, 0.9f, Lens::FOV_LENS);
        s.SetRadialLensParameters(k); show_plain(8, 1, 0, s);
        ChSegmentationCamera c(b, 30.f, f, 64, 48, 1.408f);
        show_plain(9, 0, 0, c);
        ChSegmentationCamera d(b, 5.f, f, 40, 30, 0.9f, Lens::RADIAL);
        d.SetRadialLensParameters(k); show_plain(9, 1, 0, d);
    }
    {
        ChLidarSensor a(b, 5.f, f, 90, 30, 6.2831855f, 0.2618f, -0.2618f, 100.f);
        show(0, 0, a);
        for (int i = 0; i < 5; i++) {
            ChLidarSensor s(b, 10.f, f, 8 + i, 4, 1.5f, 0.3f, -0.1f, 40.f,
                            i % 2 ? LidarBeamShape::ELLIPTICAL : LidarBeamShape::RECTANGULAR, 1 + i, 0.002f, 0.004f,
                            (LidarReturnMode)i, 0.05f);
            show(1 + i, 0, s);
        }
    }
    {
        ChRadarSensor a(b, 5.f, f, 100, 50, 2.f, 0.5f, 100.f);
        show(0, 0, a);
        ChRadarSensor s(b, 7.f, f, 16, 9, 1.25f, 0.4f, 60.f, 0.25f);
        show(1, 0, s);
    }
    {
        ChVulkanCameraSensor a(b, 30.f, f, 64, 48, 1.408f);
        show(0, 0, a);
        ChVulkanCameraSensor s(b, 12.5f, f, 80, 45, 0.9f, 3, 1.5f);
        show(1, 0, s);
        s.SetHFOV(1.2f); show(1, 1, s);
        s.SetGamma(2.4f); show(1, 2, s);
        s.SetSampleFactor(2); show(1, 3, s);
    }
}
CPP
"$compiler" "${flags[@]}" -DCH_API_COMPILE_SENSOR "$out/settings.cpp" "$sensor"/sensors/ChVulkan{,Camera}Sensor.cpp "$out"/obj/*.o -L"$build/lib" -lChrono_core \
    -no-pie -Wl,--unresolved-symbols=ignore-all -Wl,-rpath,"$build/lib" -o "$out/settings"
"$out/settings" > "$out/settings.csv"
# ChFilterAccess of the eleven buffer types of the ray-traced sensors, on a camera of 10 Hz. Rows of OUT/access.csv:
#   0,case,kind,lag,window                      a new sensor and filter; kind as BufferKind::ALL
#   1,case,width,height,launched,stamp,returns,dual,invalid,clusters    Apply on a buffer whose bytes all are
#                                               launched; cluster i holds launched + i in each of its 7 values
#   2,case,lag                                  SetLag between two launches
#   3,case,time,width,height,launched,stamp,returns,dual,invalid,clusters,first byte,last byte    GetBuffer; the last
#                                               byte belongs to element width * height; zeros before the first delivery
cat > "$out/access.cpp" <<'CPP'
#include <cstdio>
#include <cstring>
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono_sensor/filters/ChFilterAccess.h"
#include "chrono_sensor/sensors/ChCameraSensor.h"
using namespace chrono;
using namespace chrono::sensor;
static int number = 0;
// The metadata: nothing for images, the counts of a lidar buffer, the counts and clusters of a radar buffer.
template <class B> void fill(SensorBufferT<B>&, unsigned) {}
template <class B> void fill(LidarBufferT<B>& b, unsigned n) {
    b.Dual_return = number % 2;
    b.Beam_return_count = 3 + n % 4;
}
template <class B> void fill(RadarBufferT<B>& b, unsigned n) {
    b.Beam_return_count = 2 + n % 5;
    b.invalid_returns = n;
    b.Num_clusters = n % 3;
    b.centroids.clear(); b.avg_velocity.clear(); b.amplitudes.clear();
    for (int i = 0; i < b.Num_clusters; i++) {
        float v = float(n + i);
        b.centroids.push_back({v, v, v});
        b.avg_velocity.push_back({v, v, v});
        b.amplitudes.push_back(v);
    }
}
template <class B> void meta(const SensorBufferT<B>&) { std::printf(",0,0,0,0"); }
template <class B> void meta(const LidarBufferT<B>& b) { std::printf(",%u,%d,0,0", b.Beam_return_count, (int)b.Dual_return); }
template <class B> void meta(const RadarBufferT<B>& b) {
    std::printf(",%d,0,%d,%d", b.Beam_return_count, b.invalid_returns, b.Num_clusters);
}
template <class Buffer, class User, class Pixel> void run(ChSystem& sys, std::shared_ptr<ChBody> body, int kind) {
    const float lags[] = {0.f, 0.25f, 0.1f, 0.3f};
    const float windows[] = {0.f, 0.f, 0.05f, 0.f};
    for (int c = 0; c < 4; c++, number++) {
        sys.SetChTime(0);
        auto sensor = chrono_types::make_shared<ChCameraSensor>(body, 10.f, ChFrame<double>(), 4, 2, 1.f);
        sensor->SetLag(lags[c]);
        sensor->SetCollectionWindow(windows[c]);
        auto in = chrono_types::make_shared<Buffer>();
        in->Buffer = std::shared_ptr<Pixel[]>(new Pixel[32]);
        std::shared_ptr<SensorBuffer> buffer = in;
        ChFilterAccess<Buffer, User> filter;
        filter.Initialize(sensor, buffer);
        std::printf("0,%d,%d,%.9g,%.9g\n", number, kind, lags[c], windows[c]);
        for (unsigned n = 1; n <= 9; n++) {
            double t = 0.1 * n;
            sys.SetChTime(t);
            in->Width = 4;
            in->Height = 2 + n % 2;
            in->LaunchedCount = n;
            in->TimeStamp = (float)t;
            std::memset((void*)in->Buffer.get(), n, 32 * sizeof(Pixel));
            fill(*in, n);
            std::printf("1,%d,%u,%u,%u,%.9g", number, in->Width, in->Height, n, in->TimeStamp);
            meta(*in);
            std::printf("\n");
            filter.Apply();
            if (c == 3 && n == 4) {
                sensor->SetLag(0.12f);
                std::printf("2,%d,%.9g\n", number, 0.12f);
            }
            // At the launch, between two launches and at the exact end of the lag. The case 2 reads only once in a while,
            // so its queue drops buffers.
            for (double r : {t, t + 0.05, (double)(in->TimeStamp + sensor->GetLag())}) {
                if (r >= t + 0.1 || (c == 2 && n % 4))
                    continue;
                sys.SetChTime(r);
                auto user = filter.GetBuffer();
                std::printf("3,%d,%.17g,%u,%u,%u,%.9g", number, r, user->Width, user->Height, user->LaunchedCount,
                            user->TimeStamp);
                meta(*user);
                const auto* bytes = reinterpret_cast<const unsigned char*>(user->Buffer.get());
                const size_t size = user->Width * user->Height * sizeof(Pixel);
                std::printf(",%d,%d\n", size ? bytes[0] : 0, size ? bytes[size - 1] : 0);
            }
        }
    }
}
int main() {
    ChSystemNSC sys;
    auto body = chrono_types::make_shared<ChBody>();
    sys.AddBody(body);
    run<SensorHostR8Buffer, UserR8BufferPtr, char>(sys, body, 0);
    run<SensorHostRGBA8Buffer, UserRGBA8BufferPtr, PixelRGBA8>(sys, body, 1);
    run<SensorHostRGBA16Buffer, UserRGBA16BufferPtr, PixelRGBA16>(sys, body, 2);
    run<SensorHostRGBDHalf4Buffer, UserRGBDHalf4BufferPtr, PixelRGBDHalf4>(sys, body, 3);
    run<SensorHostSemanticBuffer, UserSemanticBufferPtr, PixelSemantic>(sys, body, 5);
    run<SensorHostDepthBuffer, UserDepthBufferPtr, PixelDepth>(sys, body, 6);
    run<SensorHostNormalBuffer, UserNormalBufferPtr, PixelNormal>(sys, body, 8);
    run<SensorHostDIBuffer, UserDIBufferPtr, PixelDI>(sys, body, 9);
    run<SensorHostXYZIBuffer, UserXYZIBufferPtr, PixelXYZI>(sys, body, 10);
    run<SensorHostRadarBuffer, UserRadarBufferPtr, RadarReturn>(sys, body, 11);
    run<SensorHostRadarXYZBuffer, UserRadarXYZBufferPtr, RadarXYZReturn>(sys, body, 12);
}
CPP
"$compiler" "${flags[@]}" "$out/access.cpp" "$out"/obj/*.o -L"$build/lib" -lChrono_core \
    -no-pie -Wl,--unresolved-symbols=ignore-all -Wl,-rpath,"$build/lib" -o "$out/access"
"$out/access" > "$out/access.csv"
# The point cloud windows: ChFilterVisualizePointCloud, ChFilterRadarXYZVisualize and ChFilterRadarVisualizeCluster with
# USE_SENSOR_GLFW on a stand-in of OpenGL that keeps the matrices of the fixed-function calls in f64, as the OpenGL 2.1
# specification defines them, and the vertices of glBegin. Rows of OUT/window.csv:
#   0,case,kind,clusters,points,a,b,c,d         kind 0 lidar (a is the zoom), 1 radar, 2 radar clusters (field of view,
#                                               vertical field of view, near and far plane)
#   1,case,width,height,m00,m01,...,m33         the size of the window and projection times model view, by rows
#   2,case,input...,x,y,z,r,g,b                 the element of the buffer (4 values of a lidar, 8 of a radar), its vertex
#                                               and color
#   3,case,vertices                             the vertices that Apply draws
gl=$out/gl
mkdir -p "$gl/GL" "$gl/GLFW" "$gl/obj"
cat > "$gl/GL/glew.h" <<'H'
#pragma once
#include <array>
#include <cmath>
#include <cstddef>
#include <vector>
typedef int GLsizei;
typedef std::array<double, 16> HostMatrix;  // by rows
struct HostGl {
    std::vector<HostMatrix> stack[2] = {{HostMatrix{}}, {HostMatrix{}}};
    int mode = 0;
    float color[3] = {1, 1, 1};
    std::vector<std::array<float, 6>> vertices;
    HostMatrix drawn[2];
};
inline HostGl host_gl;
inline HostMatrix host_product(const HostMatrix& a, const HostMatrix& b) {
    HostMatrix c{};
    for (int i = 0; i < 4; i++)
        for (int j = 0; j < 4; j++)
            for (int k = 0; k < 4; k++)
                c[4 * i + j] += a[4 * i + k] * b[4 * k + j];
    return c;
}
inline void host_multiply(const HostMatrix& m) {
    auto& top = host_gl.stack[host_gl.mode].back();
    top = host_product(top, m);
}
enum { GL_MODELVIEW = 0, GL_PROJECTION = 1, GL_COLOR_BUFFER_BIT = 0x4000, GL_POINTS = 0 };
inline void glMatrixMode(int mode) { host_gl.mode = mode; }
inline void glLoadIdentity() { host_gl.stack[host_gl.mode].back() = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1}; }
inline void glPushMatrix() { auto& s = host_gl.stack[host_gl.mode]; s.push_back(HostMatrix(s.back())); }
inline void glPopMatrix() { host_gl.stack[host_gl.mode].pop_back(); }
inline void glOrtho(double l, double r, double b, double t, double n, double f) {
    host_multiply({2 / (r - l), 0, 0, -(r + l) / (r - l), 0, 2 / (t - b), 0, -(t + b) / (t - b), 0, 0, -2 / (f - n),
                   -(f + n) / (f - n), 0, 0, 0, 1});
}
inline void glFrustum(double l, double r, double b, double t, double n, double f) {
    host_multiply({2 * n / (r - l), 0, (r + l) / (r - l), 0, 0, 2 * n / (t - b), (t + b) / (t - b), 0, 0, 0,
                   -(f + n) / (f - n), -2 * f * n / (f - n), 0, 0, -1, 0});
}
inline void glRotatef(float angle, float x, float y, float z) {
    double a = angle * std::acos(-1.) / 180, n = std::sqrt(double(x) * x + double(y) * y + double(z) * z);
    double c = std::cos(a), s = std::sin(a), X = x / n, Y = y / n, Z = z / n;
    host_multiply({X * X * (1 - c) + c, X * Y * (1 - c) - Z * s, X * Z * (1 - c) + Y * s, 0,
                   Y * X * (1 - c) + Z * s, Y * Y * (1 - c) + c, Y * Z * (1 - c) - X * s, 0,
                   X * Z * (1 - c) - Y * s, Y * Z * (1 - c) + X * s, Z * Z * (1 - c) + c, 0, 0, 0, 0, 1});
}
inline void glViewport(int, int, int, int) {}
inline void glClear(int) {}
inline void glPointSize(float) {}
inline void glBegin(int) { host_gl.vertices.clear(); }
inline void glEnd() { host_gl.drawn[0] = host_gl.stack[0].back(); host_gl.drawn[1] = host_gl.stack[1].back(); }
inline void glFlush() {}
inline void glColor3f(float r, float g, float b) { host_gl.color[0] = r; host_gl.color[1] = g; host_gl.color[2] = b; }
inline void glVertex3f(float x, float y, float z) {
    host_gl.vertices.push_back({x, y, z, host_gl.color[0], host_gl.color[1], host_gl.color[2]});
}
H
cat > "$gl/GLFW/glfw3.h" <<'H'
#pragma once
struct GLFWwindow { int width, height; };
inline void glfwDestroyWindow(GLFWwindow* w) { delete w; }
inline void glfwMakeContextCurrent(GLFWwindow*) {}
inline void glfwSwapBuffers(GLFWwindow*) {}
inline void glfwPollEvents() {}
inline void glfwSetWindowSize(GLFWwindow* w, int width, int height) { *w = {width, height}; }
inline void glfwGetFramebufferSize(GLFWwindow* w, int* width, int* height) { *width = w->width; *height = w->height; }
H
cat > "$gl/window.cpp" <<'CPP'
#include <cstdio>
#include <functional>
#include <sstream>
// The members of the filters are private: the standard headers come first.
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChSystemNSC.h"
#define private public
#define protected public
#include "chrono_sensor/filters/ChFilterRadarVisualizeCluster.h"
#include "chrono_sensor/filters/ChFilterRadarXYZVisualize.h"
#include "chrono_sensor/filters/ChFilterVisualizePointCloud.h"
#undef private
#undef protected
#include "chrono_sensor/sensors/ChLidarSensor.h"
#include "chrono_sensor/sensors/ChRadarSensor.h"
using namespace chrono;
using namespace chrono::sensor;
// The base class without its image window: ChFilterVisualize.cpp needs a real OpenGL.
ChFilterVisualize::ChFilterVisualize(int w, int h, std::string name, bool fullscreen)
    : ChFilter(name), m_w(w), m_h(h), m_fullscreen(fullscreen) {}
ChFilterVisualize::~ChFilterVisualize() {}
void ChFilterVisualize::Apply() {}
void ChFilterVisualize::Initialize(std::shared_ptr<ChSensor>, std::shared_ptr<SensorBuffer>&) {}
void ChFilterVisualize::CreateGlfwWindow(std::string) { m_window.reset(new GLFWwindow{m_w, m_h}); }
std::mutex ChFilterVisualize::s_glfwMutex;
int ChFilterVisualize::s_windowCount = 0;
static int number = 0;
template <class Filter, class Buffer, class Pixel>
void show(int kind, std::shared_ptr<ChSensor> sensor, Filter& filter, std::vector<Pixel> points, int clusters,
          std::vector<float> view) {
    auto buffer = std::make_shared<Buffer>();
    buffer->Width = static_cast<unsigned>(points.size() + 1);
    buffer->Height = 1;
    // One element beyond the returns stays out of the window.
    buffer->Buffer = std::shared_ptr<Pixel[]>(new Pixel[points.size() + 1]());
    std::copy(points.begin(), points.end(), buffer->Buffer.get());
    buffer->Beam_return_count = static_cast<unsigned>(points.size());
    if constexpr (std::is_same_v<Pixel, RadarXYZReturn>)
        buffer->Num_clusters = clusters;
    std::shared_ptr<SensorBuffer> in = buffer;
    filter.Initialize(sensor, in);
    filter.Apply();
    view.resize(4);
    std::printf("0,%d,%d,%d,%zu", number, kind, clusters, points.size());
    for (float v : view)
        std::printf(",%.17g", v);
    std::printf("\n1,%d,%d,%d", number, filter.m_window->width, filter.m_window->height);
    for (double v : host_product(host_gl.drawn[1], host_gl.drawn[0]))
        std::printf(",%.17g", v);
    std::printf("\n");
    for (size_t i = 0; i < host_gl.vertices.size(); i++) {
        std::printf("2,%d", number);
        for (size_t k = 0; k < sizeof(Pixel) / 4; k++)
            std::printf(",%.9g", reinterpret_cast<float*>(&points[i])[k]);
        for (float v : host_gl.vertices[i])
            std::printf(",%.9g", v);
        std::printf("\n");
    }
    std::printf("3,%d,%zu\n", number++, host_gl.vertices.size());
}
int main() {
    ChSystemNSC sys;
    auto body = chrono_types::make_shared<ChBody>();
    sys.AddBody(body);
    ChFrame<double> pose;
    auto lidar = chrono_types::make_shared<ChLidarSensor>(body, 10.f, pose, 4, 2, 1.f, 0.2f, -0.2f, 100.f);
    unsigned state = 7;
    auto next = [&state](float low, float high) {
        state = state * 1664525u + 1013904223u;
        return low + (high - low) * ((state >> 8) / 16777216.f);
    };
    for (float zoom : {1.f, 0.37f, 12.5f}) {
        ChFilterVisualizePointCloud filter(640, 480, zoom);
        std::vector<PixelXYZI> points;
        for (int i = 0; i < 12; i++)
            points.push_back({next(-30, 30), next(-30, 30), next(-5, 5), next(0, 1.2f)});
        show<ChFilterVisualizePointCloud, SensorDeviceXYZIBuffer>(0, lidar, filter, points, 0, {zoom});
    }
    struct Lens { float h, v, far, near; };
    for (Lens l : {Lens{1.f, 0.4f, 100.f, 0.2f}, Lens{2.7f, 0.1f, 350.f, 1.f}, Lens{0.3f, 1.9f, 20.f, 0.013f}}) {
        auto radar = chrono_types::make_shared<ChRadarSensor>(body, 10.f, pose, 4, 2, l.h, l.v, l.far, l.near);
        for (int clusters : {0, 1, 3}) {
            std::vector<RadarXYZReturn> points;
            for (int i = 0; i < 8; i++)
                points.push_back({next(0, 50), next(-20, 20), next(-5, 5), next(-3, 3), next(-3, 3), next(-3, 3),
                                  next(0, 1.5f), static_cast<float>(clusters ? i % clusters : 0)});
            ChFilterRadarXYZVisualize all(640, 480, 1.f);
            show<ChFilterRadarXYZVisualize, SensorDeviceRadarXYZBuffer>(1, radar, all, points, clusters, {l.h, l.v, l.near, l.far});
            ChFilterRadarVisualizeCluster grouped(640, 480, 1.f);
            show<ChFilterRadarVisualizeCluster, SensorDeviceRadarXYZBuffer>(2, radar, grouped, points, clusters, {l.h, l.v, l.near, l.far});
        }
    }
}
CPP
for f in "$sensor"/filters/{ChFilterVisualizePointCloud,ChFilterRadarXYZVisualize,ChFilterRadarVisualizeCluster}.cpp "$gl/window.cpp"; do
    "$compiler" "${flags[@]}" -I"$gl" -DUSE_SENSOR_GLFW -DCH_API_COMPILE_SENSOR -c "$f" -o "$gl/obj/$(basename "$f" .cpp).o" &
done
wait
others=()
for f in "$out"/obj/*.o; do
    case $f in *Visualize*) ;; *) others+=("$f") ;; esac
done
"$compiler" "$gl"/obj/*.o "${others[@]}" -L"$build/lib" -lChrono_core -no-pie -Wl,--unresolved-symbols=ignore-all \
    -Wl,-rpath,"$build/lib" -o "$gl/window"
"$gl/window" > "$out/window.csv"
