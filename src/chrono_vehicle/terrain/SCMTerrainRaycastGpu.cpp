// SCMTerrainRaycastGpu.cpp -- SCMLoader::ComputeRayCastGpu (GPU ray-cast backend host packing). Compiled in every
// build; without GPU support (CHRONO_VEHICLE_SCM_GPU undefined) ComputeRayCastGpu declines and the CPU path runs.
//
// Same I/O contract as ComputeRayCastGpuReference (SCMTerrain.cpp): produces a vector<RaycastHit>,
// consumed identically by ComputeInternalForces() regardless of which backend produced it. This does
// not reproduce Bullet's hits: on demo_ROBOT_Viper_SCM the wheel sinks ~5.5 cm here against ~4.3 cm
// through ChCollisionSystem::RayHit. The difference is in the formulation, not this implementation --
// ComputeRayCastGpuReference, which is the same algorithm on the CPU, lands within 0.09% of these
// kernels. Ruled out along the way: the contact-force backend (~2%), the collision margin (the
// envelope is 0 for these models, so the margin is just the 5 mm mesh thickness; zeroing it moves
// sinkage 4.7 mm, not 12), and kernel precision (FP32 vs FP64 is 3 um).

#include <vector>

#include "chrono_vehicle/terrain/SCMTerrain.h"

#ifdef CHRONO_VEHICLE_SCM_GPU
    #include <algorithm>
    #include <iostream>
    #include <limits>
    #include <mutex>
    #include <utility>
    #include <unordered_map>

    #include "chrono/physics/ChBody.h"
    #include "chrono/collision/ChCollisionShapeTriangleMesh.h"
    #include "chrono/geometry/ChTriangleMeshConnected.h"

    #include "chrono_vehicle/terrain/SCMGpu.h"
    #include "chrono_vehicle/terrain/SCMRaycastGpu.h"
#endif

namespace chrono {
namespace vehicle {

#ifdef CHRONO_VEHICLE_SCM_GPU

namespace {

using scm::gpu::RaycastBodyMargin;
using scm::gpu::RaycastBodyTransform;
using scm::gpu::RaycastFace;
using scm::gpu::RaycastQuery;
using scm::gpu::RaycastResult;
using scm::gpu::RaycastVertex;

// Local bounds stay valid until the collision geometry changes.
struct LocalBox {
    double x0, y0, z0, x1, y1, z1;
};

// FP32 by default on every platform, so a model produces the same trajectory on AMD and NVIDIA. The kernels
// can run in FP64 -- and MI300X-class parts have the throughput for it, unlike consumer NVIDIA cards where
// FP64 is deliberately throttled -- but making the default depend on the vendor would mean the same build of
// the same model diverging by hardware, which is worse than the precision itself. FP32 was validated against
// the CPU reference on AMD at zero hit difference and 0-0.12% per-wheel force error, and the ray cast feeds a
// soil model whose parameters are empirical to well under that. FP64 is selected per terrain with
// SCMTerrain::GpuSettings::raycast_fp64.
//
// GPU state for one precision, shared by all terrains in the process. A step uses the context's device
// buffers from upload through readback, so whole steps are serialized on the mutex.
struct RaycastGpuState {
    std::mutex mtx;
    bool created = false;
    ScmRaycastGpuContext* ctx = nullptr;  // null when no usable device is present; callers then use the CPU path

    // Cache the exact local geometry uploaded to this precision's context. Collision models,
    // mesh buffers and instance frames can change without replacing a body or its model.
    std::vector<RaycastVertex> vertices;
    std::vector<RaycastFace> faces;
    std::vector<RaycastBodyMargin> margins;
    std::vector<LocalBox> boxes;
};

RaycastGpuState& GpuState(bool fp64) {
    static RaycastGpuState states[2];
    return states[fp64 ? 1 : 0];
}

// Local-space (body-relative) mesh extraction, appended into shared buffers with this body's vertex
// offset baked into its faces' indices. Unlike ComputeRayCastGpuReference's ExtractRaycastWorldTriangles,
// this does NOT transform to world space -- the kernel does that per-query, once per body per step,
// via the small per-body transform uploaded alongside.
void AppendLocalMesh(ChBody* body,
                     int body_slot,
                     std::vector<RaycastVertex>& verts,
                     std::vector<RaycastFace>& faces,
                     double& out_margin,
                     LocalBox& out_box) {
    out_margin = 0;
    out_box = {1e30, 1e30, 1e30, -1e30, -1e30, -1e30};
    auto model = body->GetCollisionModel();
    if (!model)
        return;

    out_margin = model->GetEnvelope();

    for (const auto& inst : model->GetShapeInstances()) {
        if (inst.shape->GetType() != ChCollisionShape::TRIANGLEMESH)
            continue;

        auto mesh_shape = std::static_pointer_cast<ChCollisionShapeTriangleMesh>(inst.shape);
        auto trimesh = std::dynamic_pointer_cast<ChTriangleMeshConnected>(mesh_shape->GetMesh());
        if (!trimesh)
            continue;

        const auto& src_verts = trimesh->GetCoordsVertices();
        const auto& src_faces = trimesh->GetIndicesVertices();
        ChFrame<> shape_frame = inst.frame;

        int32_t local_vertex_offset = static_cast<int32_t>(verts.size());
        for (const auto& v : src_verts) {
            ChVector3d wv = shape_frame.TransformPointLocalToParent(v);  // shape-local -> model-local
            verts.push_back({wv.x(), wv.y(), wv.z()});
            out_box.x0 = std::min(out_box.x0, wv.x());
            out_box.y0 = std::min(out_box.y0, wv.y());
            out_box.z0 = std::min(out_box.z0, wv.z());
            out_box.x1 = std::max(out_box.x1, wv.x());
            out_box.y1 = std::max(out_box.y1, wv.y());
            out_box.z1 = std::max(out_box.z1, wv.z());
        }
        for (const auto& f : src_faces) {
            RaycastFace rf;
            rf.i0 = local_vertex_offset + f.x();
            rf.i1 = local_vertex_offset + f.y();
            rf.i2 = local_vertex_offset + f.z();
            rf.body_slot = body_slot;
            rf.radius = mesh_shape->GetRadius();
            faces.push_back(rf);
        }
    }
}

void WarnNoMeshGeometryOnce() {
    static bool warned = false;
    if (warned)
        return;
    warned = true;
    std::cerr << "SCM ray-cast: GPU backend requires triangle-mesh collision geometry; none found on the "
                 "active-domain bodies. Using the CPU ray-cast path." << std::endl;
}

// The mesh API exposes mutable vertex/index vectors with no revision counter. Compare values,
// not backing-storage addresses. Rigid motion changes only the per-step world transform.
bool EnsureLocalMesh(RaycastGpuState& state, const std::vector<ChBody*>& candidates) {
    std::vector<RaycastVertex> vertices;
    std::vector<RaycastFace> faces;
    std::vector<RaycastBodyMargin> margins;
    std::vector<LocalBox> boxes(candidates.size());
    margins.reserve(candidates.size());
    vertices.reserve(state.vertices.size());
    faces.reserve(state.faces.size());
    for (std::size_t i = 0; i < candidates.size(); ++i) {
        double envelope = 0;
        const int begin = static_cast<int>(faces.size());
        AppendLocalMesh(candidates[i], static_cast<int>(i), vertices, faces, envelope, boxes[i]);
        margins.push_back({envelope, begin, static_cast<int>(faces.size())});
    }
    if (faces.empty()) {
        WarnNoMeshGeometryOnce();
        return false;
    }

    const auto same_vertex = [](const RaycastVertex& a, const RaycastVertex& b) {
        return a.x == b.x && a.y == b.y && a.z == b.z;
    };
    const auto same_face = [](const RaycastFace& a, const RaycastFace& b) {
        return a.i0 == b.i0 && a.i1 == b.i1 && a.i2 == b.i2 && a.body_slot == b.body_slot && a.radius == b.radius;
    };
    const auto same_range = [](const RaycastBodyMargin& a, const RaycastBodyMargin& b) {
        return a.margin == b.margin && a.face_begin == b.face_begin && a.face_end == b.face_end;
    };
    if (std::equal(margins.begin(), margins.end(), state.margins.begin(), state.margins.end(), same_range) &&
        std::equal(faces.begin(), faces.end(), state.faces.begin(), state.faces.end(), same_face) &&
        std::equal(vertices.begin(), vertices.end(), state.vertices.begin(), state.vertices.end(), same_vertex))
        return true;

    // A partial upload invalidates the old device data even if the next step reverts the edit.
    state.margins.clear();
    if (scm_raycast_gpu_upload_mesh(state.ctx, vertices.data(), static_cast<int>(vertices.size()), faces.data(),
                                    static_cast<int>(faces.size()), margins.data(), static_cast<int>(margins.size())))
        return false;
    state.vertices = std::move(vertices);
    state.faces = std::move(faces);
    state.margins = std::move(margins);
    state.boxes = std::move(boxes);
    return true;
}

RaycastBodyTransform BuildTransform(ChBody* body, const LocalBox& box) {
    ChFrame<> f = body->GetFrameRefToAbs();
    ChVector3d p = f.GetPos();
    ChMatrix33<> R = f.GetRotMat();
    RaycastBodyTransform t;
    t.px = p.x();
    t.py = p.y();
    t.pz = p.z();
    t.r00 = R(0, 0);
    t.r01 = R(0, 1);
    t.r02 = R(0, 2);
    t.r10 = R(1, 0);
    t.r11 = R(1, 1);
    t.r12 = R(1, 2);
    t.r20 = R(2, 0);
    t.r21 = R(2, 1);
    t.r22 = R(2, 2);

    // World AABB: transform the eight corners of the local box. Eight points per body per step is
    // nothing next to the per-triangle work it lets the kernel skip.
    double lo[3] = {1e30, 1e30, 1e30};
    double hi[3] = {-1e30, -1e30, -1e30};
    for (int c = 0; c < 8; ++c) {
        ChVector3d corner((c & 1) ? box.x1 : box.x0, (c & 2) ? box.y1 : box.y0, (c & 4) ? box.z1 : box.z0);
        ChVector3d w = f.TransformPointLocalToParent(corner);
        lo[0] = std::min(lo[0], w.x()); hi[0] = std::max(hi[0], w.x());
        lo[1] = std::min(lo[1], w.y()); hi[1] = std::max(hi[1], w.y());
        lo[2] = std::min(lo[2], w.z()); hi[2] = std::max(hi[2], w.z());
    }
    // Inflate slightly. The box is only a rejection test, so being generous costs a few extra
    // triangle tests, while being tight risks dropping a grazing hit once the bounds are rounded to
    // float for the FP32 kernel.
    const double eps = 1e-3;
    t.bx0 = lo[0] - eps; t.by0 = lo[1] - eps; t.bz0 = lo[2] - eps;
    t.bx1 = hi[0] + eps; t.by1 = hi[1] + eps; t.bz1 = hi[2] + eps;
    return t;
}

}  // namespace

bool SCMLoader::ComputeRayCastGpu(std::vector<RaycastHit>& out_hits, int& num_ray_casts) {
    num_ray_casts = 0;

    // No usable device: decline, so the caller runs the CPU path and does not count a GPU step.
    if (!scm_gpu_device_available())
        return false;

    const bool fp64 = m_gpu_settings.raycast_fp64;
    RaycastGpuState& state = GpuState(fp64);
    std::lock_guard<std::mutex> lock(state.mtx);

    if (!state.created) {
        state.ctx = scm_raycast_gpu_create(0, fp64 ? ScmRaycastGpuPrecision::kFP64 : ScmRaycastGpuPrecision::kFP32);
        state.created = true;
    }
    ScmRaycastGpuContext* ctx = state.ctx;
    if (!ctx)
        return false;

    std::vector<ChBody*> candidates;
    DiscoverRaycastCandidates(candidates);
    if (candidates.empty())
        return false;

    if (!EnsureLocalMesh(state, candidates))
        return false;

    // Per-body transform: genuinely per-step data, always rebuilt and uploaded.
    std::vector<RaycastBodyTransform> xforms;
    xforms.reserve(candidates.size());
    const auto& boxes = state.boxes;
    if (boxes.size() != candidates.size())
        return false;
    for (std::size_t i = 0; i < candidates.size(); ++i)
        xforms.push_back(BuildTransform(candidates[i], boxes[i]));

    int xform_rc = scm_raycast_gpu_upload_transforms(ctx, xforms.data(), static_cast<int>(xforms.size()));
    if (xform_rc != 0)
        return false;

    // Footprint of each candidate body in the SCM plane. A ray is cast along the SCM normal, so in
    // SCM-local coordinates it is exactly vertical and a node outside every body's (x,y) footprint
    // cannot produce a hit. Testing that first keeps the ray budget proportional to the geometry
    // instead of to the active domain the user happened to declare -- with obstacles the two differ
    // by an order of magnitude, and every wasted node costs a height lookup, a query slot, a device
    // copy and a block launch.
    struct Footprint {
        double x0, y0, x1, y1;
    };
    std::vector<Footprint> footprints;
    footprints.reserve(candidates.size());
    for (std::size_t i = 0; i < candidates.size(); ++i) {
        const LocalBox& lb = boxes[i];
        ChFrame<> bf = candidates[i]->GetFrameRefToAbs();
        Footprint fp{1e30, 1e30, -1e30, -1e30};
        for (int c = 0; c < 8; ++c) {
            ChVector3d corner((c & 1) ? lb.x1 : lb.x0, (c & 2) ? lb.y1 : lb.y0, (c & 4) ? lb.z1 : lb.z0);
            ChVector3d loc = m_frame.TransformPointParentToLocal(bf.TransformPointLocalToParent(corner));
            fp.x0 = std::min(fp.x0, loc.x());
            fp.y0 = std::min(fp.y0, loc.y());
            fp.x1 = std::max(fp.x1, loc.x());
            fp.y1 = std::max(fp.y1, loc.y());
        }
        footprints.push_back(fp);
    }

    // Build the compacted query list (same RayOBBtest prefilter as the CPU paths).
    std::vector<RaycastQuery> queries;
    std::vector<ChVector2i> query_ij;

    for (auto& p : m_active_domains) {
        for (const auto& ij : p.m_range) {
            double x = ij.x() * m_delta;
            double y = ij.y() * m_delta;

            bool in_footprint = false;
            for (const auto& fp : footprints) {
                if (x >= fp.x0 && x <= fp.x1 && y >= fp.y0 && y <= fp.y1) {
                    in_footprint = true;
                    break;
                }
            }
            if (!in_footprint)
                continue;

            double z = GetHeight(ij);
            ChVector3d vertex_abs = m_frame.TransformPointLocalToParent(ChVector3d(x, y, z));
            ChVector3d to = vertex_abs + m_Z * m_test_offset_up;
            ChVector3d from = to - m_Z * m_test_offset_down;

            if (m_user_domains && !RayOBBtest(p, from, m_Z))
                continue;

            ++num_ray_casts;
            queries.push_back({from.x(), from.y(), from.z(), to.x(), to.y(), to.z()});
            query_ij.push_back(ij);
        }
    }

    if (queries.empty())
        return false;

    std::vector<RaycastResult> results(queries.size());
    int run_rc = scm_raycast_gpu_run(ctx, queries.data(), results.data(), static_cast<int>(queries.size()));
    if (run_rc != 0)
        return false;

    out_hits.reserve(out_hits.size() + results.size());
    for (std::size_t i = 0; i < results.size(); ++i) {
        if (!results[i].hit)
            continue;
        int slot = results[i].body_slot;
        if (slot < 0 || slot >= static_cast<int>(candidates.size()))
            continue;
        out_hits.push_back(
            {query_ij[i], candidates[slot], ChVector3d(results[i].hit_x, results[i].hit_y, results[i].hit_z)});
    }

    return true;
}

#else  // CHRONO_VEHICLE_SCM_GPU

bool SCMLoader::ComputeRayCastGpu(std::vector<RaycastHit>&, int& num_ray_casts) {
    num_ray_casts = 0;
    return false;
}

#endif  // CHRONO_VEHICLE_SCM_GPU

}  // namespace vehicle
}  // namespace chrono
