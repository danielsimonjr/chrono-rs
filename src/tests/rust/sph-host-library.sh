# Shared by the generators that run the REAL Chrono::FSI::SPH library without a CUDA device (source it).
#   sph_host_library DIR   compiles every source of the CMake targets Chrono_fsi and Chrono_fsisph into
#                          DIR/libsphhost.a and leaves the include folders to use in the array sph_host_flags
# The variables root (source folder), build (build folder with Chrono_core), eigen and compiler must be set.
# The C++ sources stay as they are. Copies in DIR/src change only in how a kernel is launched:
#   F<<<blocks, threads[, bytes[, stream]]>>>(args);  becomes  chrono_host::launch<BARRIER>(blocks, threads, bytes, F, args);
#   extern __shared__ T name[];                       becomes  T* name = (T*)chrono_host::shared.data();
#   the tests of __CUDACC__ in SphGeneral.cuh         become tests of CHRONO_HOST_KERNELS, set for the .cu files
# launch() runs the blocks one after the other. The threads of a block run one after the other too; in a kernel with
# __syncthreads() each thread is a fiber that yields at the barrier. Thrust runs on its sequential C++ device system,
# and the gpu* calls act on the memory of the host. The configuration header selects the 64-bit Real.
# Needs the headers of Thrust 2 (Debian package libthrust-dev).
sph_host_library() {
    local dir=$1 src="$1/src" jobs=()
    mkdir -p "$src/chrono_fsi/sph" "$src/chrono/gpu" "$dir/obj"
    cp -r "$root/src/chrono_fsi/sph/"{physics,math,utils} "$src/chrono_fsi/sph/"
    cat >"$src/chrono_fsi/sph/ChFsiConfigSPH.h" <<'H'
#pragma once
#include "chrono/ChConfig.h"
#define CHRONO_SPH_USE_DOUBLE
#undef CHRONO_HAS_SPLASHSURF
H
    # The vector types of the header, without its alias cuda::std, which Thrust defines.
    sed '/^\/\/ Provide cuda::std/,$d' "$root/src/chrono/gpu/ChGpuPrimitives.h" >"$src/chrono/gpu/ChGpuPrimitives.h"
    cat >>"$src/chrono/gpu/ChGpuPrimitives.h" <<'H'
static constexpr double double_max = std::numeric_limits<double>::max();
static constexpr float float_max = std::numeric_limits<float>::max();
static constexpr int int_max = std::numeric_limits<int>::max();
H
    cat >"$src/chrono/gpu/ChGpuRuntime.h" <<'H'
#pragma once
#include "chrono/gpu/ChGpuPrimitives.h"
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>
// CUDA has the floating overloads of these functions in the global namespace.
using std::abs;
using std::isfinite;
using std::max;
using std::min;
#define __restrict__ __restrict
#define GPU_PI_F 3.141592654f
#define GPU_PI 3.14159265358979323846
using gpuStream = void*;
using gpuEvent = void*;
using gpuError = int;
struct gpuDeviceProp {
    char name[16] = "host";
    std::size_t totalGlobalMem = 0, totalConstMem = 0, sharedMemPerBlock = 0, sharedMemPerBlockOptin = 0, sharedMemPerMultiprocessor = 0;
    int multiProcessorCount = 0, warpSize = 0, maxThreadsPerBlock = 0, major = 0, minor = 0;
};
enum gpuMemcpyKind { gpuMemcpyHostToDevice = 1, gpuMemcpyDeviceToHost = 2, gpuMemcpyDeviceToDevice = 3 };
static constexpr gpuError gpuSuccess = 0;
inline const char* gpuGetErrorString(gpuError) { return "host"; }
inline gpuError gpuGetLastError() { return gpuSuccess; }
template <class T>
inline gpuError gpuMalloc(T** p, std::size_t n) { *p = static_cast<T*>(std::calloc(1, n)); return *p ? gpuSuccess : 2; }
inline gpuError gpuFree(void* p) { std::free(p); return gpuSuccess; }
inline gpuError gpuMemcpy(void* d, const void* s, std::size_t n, gpuMemcpyKind) { std::memcpy(d, s, n); return gpuSuccess; }
inline gpuError gpuMemcpyAsync(void* d, const void* s, std::size_t n, gpuMemcpyKind k, gpuStream = 0) { return gpuMemcpy(d, s, n, k); }
inline gpuError gpuMemset(void* d, int v, std::size_t n) { std::memset(d, v, n); return gpuSuccess; }
#define gpuMemcpyToSymbolAsync(symbol, src, bytes) std::memcpy((void*)&symbol, src, bytes)
#define gpuMemcpyFromSymbol(dst, symbol, bytes) std::memcpy(dst, (const void*)&symbol, bytes)
inline gpuError gpuDeviceSynchronize() { return gpuSuccess; }
inline gpuError gpuGetDevice(int* d) { *d = 0; return gpuSuccess; }
inline gpuError gpuGetDeviceProperties(gpuDeviceProp*, int) { return gpuSuccess; }
inline gpuError gpuStreamCreate(gpuStream* s) { *s = nullptr; return gpuSuccess; }
inline gpuError gpuStreamDestroy(gpuStream) { return gpuSuccess; }
inline gpuError gpuStreamSynchronize(gpuStream) { return gpuSuccess; }
inline gpuError gpuEventCreate(gpuEvent* e) { *e = nullptr; return gpuSuccess; }
inline gpuError gpuEventDestroy(gpuEvent) { return gpuSuccess; }
inline gpuError gpuEventRecord(gpuEvent, gpuStream = 0) { return gpuSuccess; }
inline gpuError gpuEventSynchronize(gpuEvent) { return gpuSuccess; }
inline gpuError gpuEventElapsedTime(float* ms, gpuEvent, gpuEvent) { *ms = 0; return gpuSuccess; }
#ifdef CHRONO_HOST_KERNELS
    #include <functional>
    #include <memory>
    #include <ucontext.h>
namespace chrono_host {
struct Index { unsigned x = 0, y = 0, z = 0; };
inline Index block_idx, block_dim, thread_idx;
inline std::vector<double> shared;
inline ucontext_t scheduler;
struct Fiber {
    ucontext_t context;
    std::unique_ptr<char[]> stack{new char[1 << 16]};
    bool done = false;
};
inline std::vector<Fiber> fibers;
inline std::function<void()> body;
inline void enter() {
    body();
    fibers[thread_idx.x].done = true;
    // The context returns to the scheduler through uc_link.
}
inline void barrier() { swapcontext(&fibers[thread_idx.x].context, &scheduler); }
template <bool BARRIER, class F, class... A>
void launch(std::size_t blocks, std::size_t threads, std::size_t bytes, F f, A... a) {
    shared.assign(bytes / sizeof(double) + 1, 0);
    block_dim.x = (unsigned)threads;
    for (std::size_t b = 0; b < blocks; b++) {
        block_idx.x = (unsigned)b;
        if constexpr (!BARRIER) {
            for (std::size_t t = 0; t < threads; t++) {
                thread_idx.x = (unsigned)t;
                f(a...);
            }
        } else {
            if (fibers.size() < threads) fibers.resize(threads);
            body = [&] { f(a...); };
            for (std::size_t t = 0; t < threads; t++) {
                Fiber& r = fibers[t];
                getcontext(&r.context);
                r.context.uc_stack.ss_sp = r.stack.get();
                r.context.uc_stack.ss_size = 1 << 16;
                r.context.uc_link = &scheduler;
                r.done = false;
                makecontext(&r.context, enter, 0);
            }
            for (bool running = true; running;) {
                running = false;
                for (std::size_t t = 0; t < threads; t++) {
                    if (fibers[t].done) continue;
                    thread_idx.x = (unsigned)t;
                    swapcontext(&scheduler, &fibers[t].context);
                    running |= !fibers[t].done;
                }
            }
        }
    }
}
}  // namespace chrono_host
    #define blockIdx chrono_host::block_idx
    #define blockDim chrono_host::block_dim
    #define threadIdx chrono_host::thread_idx
    #define __syncthreads() chrono_host::barrier()
#endif
H
    sed -i -e 's/^#if defined(__CUDACC__)$/#if 0/' -e 's/^#if defined(__CUDACC__) ||.*/#if defined(CHRONO_HOST_KERNELS)/' "$src/chrono_fsi/sph/physics/SphGeneral.cuh"
    python3 - "$src/chrono_fsi/sph/physics"/*.cu <<'PY'
import re, sys
launches = 0
kernels = dict()
for path in sys.argv[1:]:
    text = open(path).read()
    for m in re.finditer(r'__global__\s+(?:inline\s+|static\s+)?void\s+(\w+)\s*\(', text):
        kernels[m[1]] = '__syncthreads' in text[m.end():text.index('\n}', m.end())]
for path in sys.argv[1:]:
    text = open(path).read()
    text = re.sub(r'extern __shared__ (\w+) (\w+)\[\];', r'\1* \2 = (\1*)chrono_host::shared.data();', text)
    out, at = [], 0
    for m in re.finditer(r'\b((\w+)(?:<[^<>;]*>)?)\s*<<<(.*?)>>>\s*\(', text):
        line = text[text.rfind('\n', 0, m.start(1)) + 1:m.start(1)]
        if '//' in line:
            continue
        depth, end = 1, m.end()
        while depth:
            depth += {'(': 1, ')': -1}.get(text[end], 0)
            end += 1
        grid = [g.strip() for g in m[3].split(',')]
        if len(grid) == 2:
            grid.append('0')
        call = 'chrono_host::launch<%s>(%s, [](auto... p) { %s(p...); }, %s' % (
            'true' if kernels[m[2]] else 'false', ', '.join(grid[:3]), m[1], text[m.end():end])
        out += [text[at:m.start(1)], call]
        at = end
        launches += 1
    out.append(text[at:])
    text = ''.join(out)
    for line in text.splitlines():
        if '<<<' in line and not line.lstrip().startswith('//'):
            sys.exit('launch not converted: %s: %s' % (path, line))
    open(path, 'w').write(text)
if not launches:
    sys.exit('no kernel launch found')
PY
    sph_host_flags=(-std=c++17 -DNDEBUG -I"$src" -I"$root/src" -I"$build" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -isystem "$eigen"
        -DTHRUST_DEVICE_SYSTEM=THRUST_DEVICE_SYSTEM_CPP -DTHRUST_HOST_SYSTEM=THRUST_HOST_SYSTEM_CPP -DCCCL_IGNORE_DEPRECATED_CPP_DIALECT)
    local file
    {
        for file in "$root"/src/chrono_fsi/ChFsi{System,FluidSystem,Interface}.cpp "$root"/src/chrono_fsi/sph/ChFsi{Problem,System,Interface,FluidSystem,Splashsurf}SPH.cpp; do
            echo "$file"
        done
        for file in "$src"/chrono_fsi/sph/{physics,utils}/*.cu; do echo "$file"; done
    } | xargs -P "$(nproc)" -I{} sh -c '
        file=$1; obj=$2; shift 2
        kernels=; case $file in *.cu) kernels="-DCHRONO_HOST_KERNELS -x c++" ;; esac
        "$@" $kernels -c "$file" -o "$obj/$(basename "$file").o"' _ {} "$dir/obj" "$compiler" -O2 -w "${sph_host_flags[@]}"
    ar rcs "$dir/libsphhost.a" "$dir"/obj/*.o
}
