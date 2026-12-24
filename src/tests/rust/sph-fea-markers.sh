#!/usr/bin/env bash
# bash sph-fea-markers.sh BUILD OUT   (shared Chrono_core build)
# Reference states, accelerations and node forces of the BCE markers on FEA meshes in the SPH step of Chrono::FSI
# (SphBceManager.cu). CUDA cannot run here, so the generator cuts the REAL kernels out of SphBceManager.cu with sed and
# compiles them unchanged on the host with the 64-bit Real (see sph-host.sh): CalcNodeDir1D_D, CalcNodeDir2D_D (with
# NODAL_DIR_METHOD 1 of the file), UpdateSegmentNormals1D_D, UpdateMeshMarker1DState_D and its Unsorted twin,
# UpdateMeshMarker2DState_D and its Unsorted twin, CalcFeaMesh1DBceAcceleration_D, CalcFeaMesh2DBceAcceleration_D, the
# host function SetMeshForceMap and the template kernel CalcMeshForces_D. Each __global__ kernel runs once per thread
# with blockIdx and threadIdx set by loops; CalcMeshForces_D runs each block on 256 std::threads that meet at a
# std::barrier in place of __syncthreads, so that its shared-memory tree runs as written. CombineNodeDirections calls
# thrust (sort_by_key, reduce_by_key, transform, scatter), which the host lacks: it is transcribed with
# std::stable_sort and a sequential sum per node (the device reduce_by_key may add the directions of a node of more than
# two elements in another order).
# The meshes: a bent cable of five nodes and four segments (cases 0 to 2 with the node directions NONE, AVERAGE and
# EXACT of SphBceManager::m_node_directions_mode), a shell fan of six nodes and five triangles (case 3) and two shell
# triangles sharing an edge with 600 markers on each, so that a node force sums more than one block of contributions
# (case 4). Each case runs three steps with new node positions, velocities and accelerations (a rigid rotation plus
# a deformation); at step 1 of case 0 the reference normal of segment 2 lies along its segment, so that
# get_projected_axes falls back to get_orthogonal_axes. The derivatives of the markers (derivVelRhoD) are random; the
# node forces are evaluated as after an explicit step (times markerMass) and after the implicit step.
# Rows (first field is the tag, c the case):
#   1 c, kind (1 cable, 2 shell), mode (0 NONE, 1 AVERAGE, 2 EXACT), nodes, elements, markers, steps, marker mass
#   2 c, e, n0, n1 [, n2]                       element nodes (flex1D_Nodes / flex2D_Nodes)
#   3 c, e, normal(3)                           initial segment reference normal (cables)
#   4 c, m, element, coords(3)                  marker element and coordinates (flex BCEsolids .z, BCEcoords)
#   5 c, s, i, pos(3), vel(3), acc(3), dir(3)   node state of step s (dir: the EXACT directions)
#   6 c, s, i, dir(3)                           node directions of CalcNodeDirections1D / 2D at step s
#   7 c, s, e, normal(3)                        segment normal after UpdateSegmentNormals1D at step s
#   8 c, s, m, pos(3), vel(3)                   marker state of UpdateMeshMarker1D/2DState_D (sorted arrays, read back
#                                               through mapOriginalToSorted); step 0 also checks the Unsorted kernel
#   9 c, s, m, acc(3)                           marker acceleration (CalcFeaMesh1D/2DBceAcceleration_D, original order)
#  10 c, i, offset                              node_offsets of SetMeshForceMap
#  11 c, k, contribution                        contributions of SetMeshForceMap
#  12 c, s, m, deriv(3)                         marker rates (derivVelRhoD x, y, z; w is random and unread)
#  13 c, s, node, implicit (0, 1), force(3)     node force of CalcMeshForces_D
set -euo pipefail
. "$(dirname "${BASH_SOURCE[0]}")/sph-host.sh"
sph_host_init "$@"
bce="$sph/SphBceManager.cu"
{
cat <<'CPP'
#include <algorithm>
#include <barrier>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <functional>
#include <initializer_list>
#include <iomanip>
#include <limits>
#include <numeric>
#include <stdexcept>
#include <thread>
#include <type_traits>
#include <vector>
#include "chrono/utils/ChConstants.h"
using std::abs;
using std::isfinite;
#include "chrono_fsi/sph/physics/SphGeneral.cuh"
#include "chrono_fsi/sph/physics/SphMarkerType.cuh"
struct Dim3 { unsigned x = 0, y = 0, z = 0; };
// threadIdx is per thread, so that the 256 threads of a CalcMeshForces_D block run at once.
static Dim3 blockIdx, blockDim;
static thread_local Dim3 threadIdx;
namespace thrust {
template <class T> using host_vector = std::vector<T>;
template <class T> using device_vector = std::vector<T>;
}
namespace chrono { namespace fsi { namespace sph {
// SphGeneral.cuh declares countersD for device compilers only: a stand-in with the counts the FEA kernels read.
static struct {
    size_t numMesh1DMarkers, startMesh1DMarkers, numMesh2DMarkers, startMesh2DMarkers, numFsiElements1D, numFsiElements2D;
} countersD;
static std::barrier<>* block_barrier = nullptr;
static void __syncthreads() { block_barrier->arrive_and_wait(); }
static Real3 shared_block[256];
#define NODAL_DIR_METHOD 1
CPP
for k in CalcFeaMesh1DBceAcceleration_D CalcFeaMesh2DBceAcceleration_D CalcNodeDir1D_D UpdateSegmentNormals1D_D \
    UpdateMeshMarker1DState_D UpdateMeshMarker1DStateUnsorted_D CalcNodeDir2D_D UpdateMeshMarker2DState_D UpdateMeshMarker2DStateUnsorted_D; do
    sed -n "/^__global__ void $k(/,/^}/p" "$bce"
done
echo 'template <uint nodes_per_marker>'
sed -n '/^__global__ void CalcMeshForces_D(/,/^}/p' "$bce" | sed 's/extern __shared__ Real3 shared_forces\[\];/Real3* shared_forces = shared_block;/'
echo 'template <class Connectivity>'
sed -n '/^void SetMeshForceMap(/,/^}/p' "$bce"
cat <<'CPP'
}}}
CPP
sph_host_epilogue
cat <<'CPP'
// CombineNodeDirections of SphBceManager.cu, transcribed without thrust.
static void CombineNodeDirections(std::vector<uint> ext_nodes, std::vector<Real3> ext_dirs, std::vector<Real3>& dirs, bool normalize) {
    std::vector<size_t> order(ext_nodes.size());
    std::iota(order.begin(), order.end(), 0);
    std::stable_sort(order.begin(), order.end(), [&](size_t a, size_t b) { return ext_nodes[a] < ext_nodes[b]; });
    std::fill(dirs.begin(), dirs.end(), mR3(0, 0, 0));
    for (size_t k = 0; k < order.size();) {
        uint node = ext_nodes[order[k]];
        Real3 sum = ext_dirs[order[k]];
        uint count = 1;
        for (k++; k < order.size() && ext_nodes[order[k]] == node; k++, count++) sum = sum + ext_dirs[order[k]];
        dirs[node] = normalize ? get_normalized(sum) : sum / Real(count);
    }
}
template <class F> static void launch(size_t n, F f) {
    blockDim.x = 1;
    threadIdx.x = 0;
    for (size_t i = 0; i < n; i++) { blockIdx.x = unsigned(i); f(); }
}
static void put(std::vector<double>& r, Real3 v) { r.insert(r.end(), {v.x, v.y, v.z}); }
static void rowv(int tag, const std::vector<double>& v) {
    csv << tag;
    for (double x : v) csv << ',' << x;
    csv << '\n';
}
// A rotation about the axis (1, 2, 3) / |.| by angle a, applied to v.
static Real3 rotate(Real3 v, double a) {
    Real3 k = get_normalized(mR3(1, 2, 3));
    return v * std::cos(a) + cross(k, v) * std::sin(a) + k * (dot(k, v) * (1 - std::cos(a)));
}

int main(int, char** argv) {
    csv.open(argv[1]);
    csv << std::setprecision(17);
    paramsD = ChFsiParamsSPH();
    Lcg rng(7);
    for (int c = 0; c < 5; c++) {
        const bool cable = c < 3;
        const int mode = cable ? c : 1;
        const int steps = 3;
        // Reference nodes.
        std::vector<Real3> ref;
        std::vector<int2> seg;
        std::vector<int3> tri;
        if (cable) {
            ref = {mR3(0, 0, 0), mR3(0.3, 0.05, 0), mR3(0.55, 0.2, 0.05), mR3(0.7, 0.45, 0.1), mR3(0.75, 0.7, 0.2)};
            for (int e = 0; e < 4; e++) seg.push_back(int2{e, e + 1});
        } else if (c == 3) {
            ref = {mR3(0, 0, 0), mR3(0.4, 0, 0.02), mR3(0.3, 0.3, -0.03), mR3(0, 0.4, 0.04), mR3(-0.3, 0.2, 0), mR3(-0.2, -0.3, 0.05)};
            for (int e = 0; e < 5; e++) tri.push_back(int3{0, 1 + e, 1 + (e + 1) % 5});
        } else {
            ref = {mR3(0, 0, 0), mR3(0.5, 0, 0), mR3(0.2, 0.4, 0.05), mR3(0.6, 0.5, -0.05)};
            tri = {int3{0, 1, 2}, int3{1, 3, 2}};
        }
        const size_t nn = ref.size(), ne = cable ? seg.size() : tri.size();
        // Markers: a grid of segment parameters and cross-section offsets, or random barycentric points and offsets.
        std::vector<uint3> solids;
        std::vector<Real3> coords;
        if (cable) {
            for (size_t e = 0; e < ne; e++)
                for (int i = 0; i <= 4; i++)
                    for (int j = -1; j <= 1; j += 2)
                        for (int k = -1; k <= 1; k += 2) {
                            solids.push_back(uint3{0u, uint(e), uint(e)});
                            coords.push_back(mR3(i / 4.0, 0.01 * j, 0.015 * k));
                        }
        } else {
            const int per = c == 3 ? 12 : 600;
            for (size_t e = 0; e < ne; e++)
                for (int k = 0; k < per; k++) {
                    double l0 = rng.next(), l1 = rng.next();
                    if (l0 + l1 > 1) { l0 = 1 - l0; l1 = 1 - l1; }
                    solids.push_back(uint3{0u, uint(e), uint(e)});
                    coords.push_back(mR3(l0, l1, rng.in(-0.02, 0.02)));
                }
        }
        const size_t nm = solids.size();
        // Initial segment reference normals (GetSegmentNormal: a fixed axis normal to the segment); case 0 gives
        // segment 2 a normal along the segment from step 1 on (set below).
        std::vector<Real3> normals;
        for (size_t e = 0; cable && e < ne; e++) {
            Real3 x = get_normalized(ref[seg[e].y] - ref[seg[e].x]), y, z;
            get_orthogonal_axes(x, y, z);
            normals.push_back(y);
        }
        const Real mass = 0.000125 * 1000;
        rowv(1, {double(c), cable ? 1.0 : 2.0, double(mode), double(nn), double(ne), double(nm), double(steps), mass});
        for (size_t e = 0; e < ne; e++) {
            if (cable) rowv(2, {double(c), double(e), double(seg[e].x), double(seg[e].y)});
            else rowv(2, {double(c), double(e), double(tri[e].x), double(tri[e].y), double(tri[e].z)});
        }
        for (size_t e = 0; cable && e < ne; e++) { std::vector<double> r = {double(c), double(e)}; put(r, normals[e]); rowv(3, r); }
        for (size_t m = 0; m < nm; m++) { std::vector<double> r = {double(c), double(m), double(solids[m].z)}; put(r, coords[m]); rowv(4, r); }
        // The force map.
        thrust::device_vector<uint> offsets, contributions;
        if (cable) SetMeshForceMap(nn, seg, solids, offsets, contributions);
        else SetMeshForceMap(nn, tri, solids, offsets, contributions);
        for (size_t i = 0; i < offsets.size(); i++) rowv(10, {double(c), double(i), double(offsets[i])});
        for (size_t k = 0; k < contributions.size(); k++) rowv(11, {double(c), double(k), double(contributions[k])});
        // Marker arrays: 3 leading fluid markers, then the mesh markers; the sorted order reverses the original one.
        const size_t start = 3, n = start + nm;
        std::vector<uint> map(n);
        for (size_t i = 0; i < n; i++) map[i] = uint(n - 1 - i);
        std::vector<Real4> pos_s(n, mR4(0, 0, 0, 0.01)), pos_u(n, mR4(0, 0, 0, 0.01));
        std::vector<Real3> vel_s(n, mR3(0)), vel_u(n, mR3(0));
        countersD.numMesh1DMarkers = cable ? nm : 0;
        countersD.startMesh1DMarkers = start;
        countersD.numMesh2DMarkers = cable ? 0 : nm;
        countersD.startMesh2DMarkers = start;
        countersD.numFsiElements1D = cable ? ne : 0;
        countersD.numFsiElements2D = cable ? 0 : ne;
        for (int s = 0; s < steps; s++) {
            // Node state: a rigid rotation by 0.4 s about (1, 2, 3) plus a deformation.
            std::vector<Real3> pos(nn), vel(nn), acc(nn), exact(nn);
            for (size_t i = 0; i < nn; i++) {
                Real3 d = mR3(0.02 * s * std::sin(3.0 * i), -0.015 * s * std::cos(2.0 * i), 0.01 * s * i);
                pos[i] = rotate(ref[i] + d, 0.4 * s) + mR3(0.1 * s, -0.05 * s, 0.02);
                vel[i] = mR3(rng.in(-1, 1), rng.in(-1, 1), rng.in(-1, 1));
                acc[i] = mR3(rng.in(-5, 5), rng.in(-5, 5), rng.in(-5, 5));
                exact[i] = get_normalized(mR3(rng.in(0.5, 1), rng.in(-0.3, 0.3), rng.in(-0.3, 0.3)));
            }
            if (c == 0 && s == 1) normals[2] = get_normalized(pos[seg[2].y] - pos[seg[2].x]);
            for (size_t i = 0; i < nn; i++) {
                std::vector<double> r = {double(c), double(s), double(i)};
                put(r, pos[i]); put(r, vel[i]); put(r, acc[i]); put(r, exact[i]);
                rowv(5, r);
            }
            // Node directions (always reported; used by the cable for AVERAGE, given for EXACT).
            std::vector<Real3> dirs(nn);
            {
                std::vector<uint> ext_nodes((cable ? 2 : 3) * ne);
                std::vector<Real3> ext_dirs(ext_nodes.size());
                if (cable) launch(ne, [&] { CalcNodeDir1D_D(ext_nodes.data(), ext_dirs.data(), pos.data(), reinterpret_cast<const uint2*>(seg.data())); });
                else launch(ne, [&] { CalcNodeDir2D_D(ext_nodes.data(), ext_dirs.data(), pos.data(), reinterpret_cast<const uint3*>(tri.data())); });
                CombineNodeDirections(ext_nodes, ext_dirs, dirs, cable ? true : NODAL_DIR_METHOD == 2);
                for (size_t i = 0; i < nn; i++) { std::vector<double> r = {double(c), double(s), double(i)}; put(r, dirs[i]); rowv(6, r); }
            }
            const bool use_dirs = mode != 0;
            const std::vector<Real3>& node_dirs = mode == 2 ? exact : dirs;
            if (cable) {
                launch(ne, [&] { UpdateSegmentNormals1D_D(normals.data(), pos.data(), reinterpret_cast<const uint2*>(seg.data())); });
                for (size_t e = 0; e < ne; e++) { std::vector<double> r = {double(c), double(s), double(e)}; put(r, normals[e]); rowv(7, r); }
                launch(nm, [&] { UpdateMeshMarker1DState_D(pos_s.data(), vel_s.data(), pos.data(), vel.data(), use_dirs, node_dirs.data(),
                    reinterpret_cast<const uint2*>(seg.data()), normals.data(), solids.data(), coords.data(), map.data()); });
                if (s == 0)
                    launch(nm, [&] { UpdateMeshMarker1DStateUnsorted_D(pos_u.data(), vel_u.data(), pos.data(), vel.data(), use_dirs, node_dirs.data(),
                        reinterpret_cast<const uint2*>(seg.data()), normals.data(), solids.data(), coords.data()); });
            } else {
                launch(nm, [&] { UpdateMeshMarker2DState_D(pos_s.data(), vel_s.data(), pos.data(), vel.data(), use_dirs, node_dirs.data(),
                    reinterpret_cast<const uint3*>(tri.data()), solids.data(), coords.data(), map.data()); });
                if (s == 0)
                    launch(nm, [&] { UpdateMeshMarker2DStateUnsorted_D(pos_u.data(), vel_u.data(), pos.data(), vel.data(), use_dirs, node_dirs.data(),
                        reinterpret_cast<const uint3*>(tri.data()), solids.data(), coords.data()); });
            }
            for (size_t m = 0; m < nm; m++) {
                const size_t o = start + m, q = map[o];
                if (s == 0 && (pos_u[o].x != pos_s[q].x || pos_u[o].y != pos_s[q].y || pos_u[o].z != pos_s[q].z || vel_u[o].x != vel_s[q].x ||
                               vel_u[o].y != vel_s[q].y || vel_u[o].z != vel_s[q].z)) {
                    std::fprintf(stderr, "sorted and unsorted kernels differ\n");
                    return 1;
                }
                std::vector<double> r = {double(c), double(s), double(m)};
                put(r, mR3(pos_s[q]));
                put(r, vel_s[q]);
                rowv(8, r);
            }
            // Accelerations in original order (map null, out_offset = start, as GetSolidMarkerAccelerations).
            std::vector<Real3> bacc(nm);
            if (cable) launch(nm, [&] { CalcFeaMesh1DBceAcceleration_D(bacc.data(), acc.data(), reinterpret_cast<const uint2*>(seg.data()), solids.data(), coords.data(), nullptr, uint(start)); });
            else launch(nm, [&] { CalcFeaMesh2DBceAcceleration_D(bacc.data(), acc.data(), reinterpret_cast<const uint3*>(tri.data()), solids.data(), coords.data(), nullptr, uint(start)); });
            for (size_t m = 0; m < nm; m++) { std::vector<double> r = {double(c), double(s), double(m)}; put(r, bacc[m]); rowv(9, r); }
            // Marker rates in sorted order, then the node forces of an explicit and of an implicit step.
            std::vector<Real4> deriv(n, mR4(0));
            for (size_t m = 0; m < nm; m++) {
                Real4 d = mR4(rng.in(-50, 50), rng.in(-50, 50), rng.in(-50, 50), rng.in(-1, 1));
                deriv[map[start + m]] = d;
                rowv(12, {double(c), double(s), double(m), d.x, d.y, d.z});
            }
            for (int implicit = 0; implicit < 2; implicit++) {
                paramsD.integration_scheme = implicit ? IntegrationScheme::IMPLICIT_SPH : IntegrationScheme::RK2;
                std::vector<Real3> forces(nn, mR3(0));
                std::barrier<> bar(256);
                block_barrier = &bar;
                blockDim.x = 256;
                for (size_t node = 0; node < nn; node++) {
                    blockIdx.x = unsigned(node);
                    std::vector<std::thread> threads;
                    for (unsigned t = 0; t < 256; t++)
                        threads.emplace_back([&, t] {
                            threadIdx.x = t;
                            if (cable) CalcMeshForces_D<2>(forces.data(), offsets.data(), contributions.data(), deriv.data(), coords.data(), map.data(), uint(start), mass);
                            else CalcMeshForces_D<3>(forces.data(), offsets.data(), contributions.data(), deriv.data(), coords.data(), map.data(), uint(start), mass);
                        });
                    for (auto& th : threads) th.join();
                }
                for (size_t i = 0; i < nn; i++) {
                    std::vector<double> r = {double(c), double(s), double(i), double(implicit)};
                    put(r, forces[i]);
                    rowv(13, r);
                }
            }
        }
    }
    return 0;
}
CPP
} > "$tmp/host.cpp"
"${CXX:-$compiler}" -std=c++20 -O0 -g0 -DNDEBUG -pthread -I"$tmp/shim" -I"$root/src" -I"$build" "$tmp/host.cpp" -o "$tmp/host"
"$tmp/host" "$out/sph-fea-markers.csv"
