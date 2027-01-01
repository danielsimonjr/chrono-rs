// Harness for the actual compute_absv kernel and get_max_vel query extracted by dem-speed-check.sh.
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <map>
#ifdef __CUDACC__
#include <cuda_runtime.h>
#include <cub/cub.cuh>
#else
#define __global__
#define __host__
struct Index { unsigned int x = 0; } blockIdx, blockDim, threadIdx;
constexpr int gpuMemcpyDeviceToHost = 0;
int gpuMemcpy(void* dst, const void* src, size_t size, int) {
    std::memcpy(dst, src, size);
    return 0;
}
namespace cub {
struct DeviceReduce {
    static int Max(void* ptr, size_t& size, float* data, float* result, unsigned int n) {
        if (!ptr)
            size = 4096;
        else
            *result = *std::max_element(data, data + n);
        return 0;
    }
};
}  // namespace cub
#endif
#ifdef __CUDACC__
#define gpuMemcpy cudaMemcpy
#define gpuMemcpyDeviceToHost cudaMemcpyDeviceToHost
#endif

void demErrchk(int result) {
    if (result != 0) {
        std::fprintf(stderr, "Runtime error %d\n", result);
        std::abort();
    }
}
std::map<void*, size_t> live;
size_t allocated = 0, released = 0;
template <typename T>
int gpuMalloc(T** data, size_t bytes) {
#ifdef __CUDACC__
    demErrchk(cudaMalloc(reinterpret_cast<void**>(data), bytes));
#else
    *data = static_cast<T*>(std::malloc(bytes));
#endif
    assert(*data);
    live[*data] = bytes;
    allocated += bytes;
    return 0;
}
int gpuFree(void* ptr) {
    released += live.at(ptr);
    live.erase(ptr);
#ifdef __CUDACC__
    return cudaFree(ptr);
#else
    std::free(ptr);
    return 0;
#endif
}

constexpr unsigned count = 513;
struct Axis {
    float* values;
    Axis() {
#ifdef __CUDACC__
        demErrchk(cudaMallocManaged(&values, count * sizeof(float)));
#else
        values = new float[count];
#endif
        std::fill_n(values, count, 0.f);
    }
    ~Axis() {
#ifdef __CUDACC__
        demErrchk(cudaFree(values));
#else
        delete[] values;
#endif
    }
    const float* data() const { return values; }
};
struct ChSystemDem_impl {
    Axis pos_X_dt, pos_Y_dt, pos_Z_dt;
    unsigned nSpheres = count;
    float get_max_vel() const;
};
#include "speed.inc"

void sample(int i) {
    size_t free_bytes = 0;
#ifdef __CUDACC__
    size_t total = 0;
    demErrchk(cudaDeviceSynchronize());
    demErrchk(cudaMemGetInfo(&free_bytes, &total));
#endif
    std::printf("step=%d allocated=%zu released=%zu live=%zu free_device_bytes=%zu\n",
                i, allocated, released, allocated - released, free_bytes);
}

int main() {
#ifdef __CUDACC__
    int devices = 0;
    if (cudaGetDeviceCount(&devices) != cudaSuccess || !devices) {
        std::puts("SKIP: CUDA device unavailable");
        return 77;
    }
    cudaDeviceProp properties;
    demErrchk(cudaGetDeviceProperties(&properties, 0));
    int driver;
    demErrchk(cudaDriverGetVersion(&driver));
    std::printf("device=%s CUDA=%d driver=%d CUB=%d\n", properties.name, CUDART_VERSION, driver, CUB_VERSION);
#else
    std::puts("Host lifecycle simulation only, 4096 scratch bytes per query. Device checks require --cuda.");
#endif
    ChSystemDem_impl sys;
    const float stationary = sys.get_max_vel();
    assert(stationary == 0);
    sys.pos_X_dt.values[count-1] = 3;
    sys.pos_Y_dt.values[count-1] = 4;
    const float moving = sys.get_max_vel();
    assert(moving == 5);
    const bool control = std::getenv("DEM_SPEED_CONTROL") != nullptr;
    std::puts(control ? "Idle control after warm-up" : "Repeated maximum queries");
    sample(0);
    constexpr int repeats = 1000;
    for (int i = 1; i <= repeats; ++i) {
        if (!control) {
            const float current = sys.get_max_vel();
            assert(current == moving);
        }
        if (i % 100 == 0)
            sample(i);
    }
    for (unsigned i = 0; i < count; ++i) {
        assert(sys.pos_X_dt.values[i] == (i == count-1 ? 3.f : 0.f));
        assert(sys.pos_Y_dt.values[i] == (i == count-1 ? 4.f : 0.f));
        assert(sys.pos_Z_dt.values[i] == 0);
    }
    if (!live.empty() || allocated != released)
        return 1;
    // Count, last velocity (all others are zero), observed maximum and
    // number of identical queries including the warm-up.
    std::printf("speed,%u,0,0,0,%g,1\n", count, stationary);
    std::printf("speed,%u,%g,%g,%g,%g,%d\n", count, sys.pos_X_dt.values[count - 1], sys.pos_Y_dt.values[count - 1],
                sys.pos_Z_dt.values[count - 1], moving, control ? 1 : repeats + 1);
    sys.nSpheres = 0;
    assert(std::isnan(sys.get_max_vel()));
    assert(live.empty());
}
