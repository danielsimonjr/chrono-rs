// Host and CUDA tests of the SCM mesh upload and ray-cast stages.
#include <algorithm>
#include <barrier>
#include <cassert>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <mutex>
#include <thread>
#include <utility>
#include <vector>

#include "chrono/physics/ChBody.h"
#include "chrono/collision/ChCollisionShapeTriangleMesh.h"
#include "chrono/geometry/ChTriangleMeshConnected.h"
#include "chrono/physics/ChContactMaterialNSC.h"
#include "chrono_vehicle/terrain/SCMRaycastGpu.h"

#ifdef CHECK_DEVICE
#include <cuda_runtime.h>
extern "C" int scm_gpu_device_available() {
    int n = 0;
    return cudaGetDeviceCount(&n) == cudaSuccess && n > 0;
}
#else
struct Index { int x = 0; };
static thread_local Index threadIdx;
static Index blockIdx;
static std::barrier sync_lanes(256);
#define __shared__ static
#define __global__
#define __device__
#define __forceinline__ inline
#define __syncthreads() sync_lanes.arrive_and_wait()
#include "kernel.inc"
#endif

static int uploads = 0;
static bool fail_upload = false;
template <class... T>
int Upload(T... args) {
    ++uploads;
    if (fail_upload)
        return 1;
#ifdef CHECK_DEVICE
    return scm_raycast_gpu_upload_mesh(args...);
#else
    return 0;
#endif
}

namespace chrono::vehicle {
#define scm_raycast_gpu_upload_mesh Upload
#include "mesh.inc"
#undef scm_raycast_gpu_upload_mesh

// Run one vertical ray from below the surface, as in the SCM CPU path.
template <class Real>
auto Check(RaycastGpuState& state, const std::vector<ChBody*>& bodies, double x, int body, double z) {
    assert(EnsureLocalMesh(state, bodies));
    std::vector<RaycastBodyTransform> transforms;
    for (size_t i = 0; i < bodies.size(); ++i)
        transforms.push_back(BuildTransform(bodies[i], state.boxes[i]));
#ifdef CHECK_DEVICE
    RaycastQuery query{x, 0, -1, x, 0, 1};
    RaycastResult result{};
    assert(scm_raycast_gpu_upload_transforms(state.ctx, transforms.data(), transforms.size()) == 0);
    assert(scm_raycast_gpu_run(state.ctx, &query, &result, 1) == 0);
#else
    std::vector<VertexDevT<Real>> vertices;
    for (auto p : state.vertices)
        vertices.push_back({Real(p.x), Real(p.y), Real(p.z)});
    std::vector<MarginDevT<Real>> margins;
    for (auto m : state.margins)
        margins.push_back({Real(m.margin), m.face_begin, m.face_end});
    std::vector<TransformDevT<Real>> poses;
    for (const auto& t : transforms)
        poses.push_back({Real(t.px), Real(t.py), Real(t.pz),
                         Real(t.r00), Real(t.r01), Real(t.r02), Real(t.r10), Real(t.r11), Real(t.r12),
                         Real(t.r20), Real(t.r21), Real(t.r22), Real(t.bx0), Real(t.by0), Real(t.bz0),
                         Real(t.bx1), Real(t.by1), Real(t.bz1)});
    QueryDevT<Real> query{Real(x), 0, -1, Real(x), 0, 1};
    ResultDevT<Real> result{};
    std::vector<std::thread> lanes;
    for (int i = 0; i < kThreadsPerRay; ++i)
        lanes.emplace_back([&, i] {
            threadIdx.x = i;
            scm_raycast_kernel(&query, 1, vertices.data(), state.faces.data(), state.faces.size(),
                               poses.data(), margins.data(), poses.size(), &result);
        });
    for (auto& lane : lanes)
        lane.join();
#endif
    assert(result.hit == (body >= 0) && result.body_slot == body);
    if (result.hit)
        assert(std::abs(result.hit_z - z) <= (sizeof(Real) == 4 ? 1e-6 : 1e-12));
    return result;
}

auto Add(ChBody& body, double x, double radius, double z = 0) {
    auto mesh = chrono_types::make_shared<ChTriangleMeshConnected>();
    mesh->AddTriangle({x-0.5,-0.5,z}, {x+0.5,-0.5,z}, {x,0.5,z});
    auto material = chrono_types::make_shared<ChContactMaterialNSC>();
    body.AddCollisionShape(chrono_types::make_shared<ChCollisionShapeTriangleMesh>(material, mesh, true, false, radius));
    body.GetCollisionModel()->SetEnvelope(0);
    return mesh;
}

template <class Real>
void Run(std::ostream* samples) {
    RaycastGpuState state;
#ifdef CHECK_DEVICE
    state.ctx = scm_raycast_gpu_create(0, sizeof(Real) == 4 ? ScmRaycastGpuPrecision::kFP32 : ScmRaycastGpuPrecision::kFP64);
    assert(state.ctx);
#endif
    // One body, two faces with different swept radii. Record the kernel's
    // result before releasing its state so both ports can replay the rays.
    for (bool reverse : {false, true}) {
        const double r0 = reverse ? 0.03 : 0.01;
        const double r1 = reverse ? 0.01 : 0.03;
        const double envelope = 0.00390625;
        auto cast = [&](double x0, double z0, double x1, double z1, double x, int slot, double level) {
            ChBody b;
            Add(b, x0, r0, z0);
            Add(b, x1, r1, z1);
            b.GetCollisionModel()->SetEnvelope(envelope);
            auto result = Check<Real>(state, {&b}, x, slot, level);
            if (samples) {
                *samples << 8 * sizeof(Real) << ',' << x0 << ',' << z0 << ',' << r0 << ',' << x1 << ',' << z1 << ',' << r1 << ',' << envelope << ',' << x << ','
                         << result.body_slot << ',' << result.hit_z << '\n';
            }
        };
        const double left = reverse ? 1 : -1;
        cast(left, 0, -left, 0, -1, 0, -0.01390625);
        cast(left, 0, -left, 0, 1, 0, -0.03390625);
        cast(left, 0, -left, 0, 0, -1, 0);
        // Both triangles cover x=0. On a tie take the first. A height
        // difference smaller than the radius difference must still win.
        cast(-0.125, 0, 0.125, 0, 0, 0, -envelope - r0);
        cast(-0.125, -0.0078125, 0.125, 0, 0, 0, -0.0078125 - envelope - r0);
        cast(-0.125, 0, 0.125, -0.0078125, 0, 0, -0.0078125 - envelope - r1);
    }
    // First body's lane 1 ties second body's lane 0. The face in lane 0
    // must win only after it moves strictly closer.
    ChBody first, second;
    Add(first, 2, 0);
    Add(first, 0, 0.01);
    Add(second, 0, 0.02);
    Check<Real>(state, {&first,&second}, 0, 0, -0.01);
    int previous = uploads;
    second.SetPos({0,0,-0.125});
    Check<Real>(state, {&first,&second}, 0, 1, -0.145);
    assert(uploads == previous);

    ChBody b;
    Add(b, 0, 0);
    Check<Real>(state, {&b}, 0, 0, 0);
    b.GetCollisionModel()->Clear();
    auto mesh = Add(b, 0, 0, 0.02);
    Check<Real>(state, {&b}, 0, 0, 0.02);
    for (auto& p : mesh->GetCoordsVertices())
        p.x() += 2;
    Check<Real>(state, {&b}, 0, -1, 0);
    Check<Real>(state, {&b}, 2, 0, 0.02);
    previous = uploads;
    b.GetCollisionModel()->SetEnvelope(0.015625f);
    fail_upload = true;
    assert(!EnsureLocalMesh(state, {&b}));
    fail_upload = false;
    b.GetCollisionModel()->SetEnvelope(0);
    Check<Real>(state, {&b}, 2, 0, 0.02);
    assert(uploads == previous + 2);
#ifdef CHECK_DEVICE
    scm_raycast_gpu_destroy(state.ctx);
#endif
    std::cout << "FP" << 8 * sizeof(Real) << " ray and upload checks passed\n";
}
}  // namespace chrono::vehicle

int main(int argc, char** argv) {
#ifdef CHECK_DEVICE
    if (!scm_gpu_device_available()) {
        std::cout << "SKIP: CUDA device unavailable\n";
        return 77;
    }
    std::cout << "CUDA device execution\n";
#else
    std::cout << "Host emulation with 256 synchronized lanes, no device execution\n";
#endif
    std::ofstream file;
    if (argc == 2) {
        file.exceptions(std::ios::badbit | std::ios::failbit);
        file.open(argv[1]);
        file << std::setprecision(17);
    }
    chrono::vehicle::Run<float>(argc == 2 ? &file : nullptr);
    chrono::vehicle::Run<double>(argc == 2 ? &file : nullptr);
    if (file.is_open())
        file.close();
}
