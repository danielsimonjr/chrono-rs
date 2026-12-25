#!/usr/bin/env bash
# bash collision-utils.sh BUILD OUT
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/collision-utils.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
# The functions of ChCollisionUtils.h on the shapes of ChConvexShape.h.
# Rows (the first value is the kind):
#   0 bin index, bins per axis; bin coordinates (Hash_Decode)
#   1 type, dimensions (3), sweep, position, rotation wxyz, envelope,
#     direction; GetSupportPoint of the type at the direction as given,
#     SupportVertNoMargin, TransformSupportVert (ConvexShapeCustom)
#   2 the same for points: type (7 hull, 12 triangle, 15 tetrahedron), count,
#     points, position, rotation, envelope, direction; GetSupportPoint,
#     TransformSupportVert, GetCenter
#   3 flat shape (0 plane, 1 disk, 2 rectangle), dimensions (3), direction;
#     1 if the result is finite, the result (zeros otherwise)
#   4 A, B, C, P; edge flag, point, barycentric (snap_to_triangle_bary)
#   5 P, five nodes, four indices; face, barycentric (FindTriIndex)
#   6 point, code; normal (get_face_normal)
#   7 half-dimensions, direction; corner (box_closest_corner)
#   8 scene, then the rows of collision-grid.sh: 0 shape, 1 body, 2 grid; and
#     3 density, active bins, leaves of each bin, leaf intersections of each
#     bin, their count, leaf numbers, shapes. The three two-level functions
#     stand in a comment of ChCollisionUtilsBroadphase.cpp; the text is
#     compiled from there. Their caller, also gone, sums the leaves and the
#     intersections of the bins before the last function.
awk '/^\/\/ TWO LEVEL FUNCTIONS/ {on=1; next} on && /^\/\*$/ {copy=1; next} on && /^\*\/$/ {exit} copy' \
    "$root/src/chrono/collision/multicore/ChCollisionUtilsBroadphase.cpp" >"$tmp/two_level.inc"
grep -q f_TL_Write_AABB_Leaf_Intersection "$tmp/two_level.inc"
cat >"$tmp/reference.cpp" <<'CPP'
#include <climits>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <numeric>
#define private public
#include "chrono/collision/multicore/ChBroadphase.h"
#undef private
#include "chrono/collision/multicore/ChCollisionUtils.h"
#include "chrono/collision/multicore/ChConvexShape.h"
namespace chrono {
namespace mc_utils {
#include "two_level.inc"
}
}
using namespace chrono;
using namespace chrono::mc_utils;

static unsigned long long seed = 0x9E3779B97F4A7C15ull;
static double uniform() {
    seed ^= seed << 13;
    seed ^= seed >> 7;
    seed ^= seed << 17;
    return (seed >> 11) * (1.0 / 9007199254740992.0);
}
static double range(double a, double b) { return a + (b - a) * uniform(); }
static void p(double x) { std::cout << ',' << x; }
static void p(const real3& v) { p(v.x), p(v.y), p(v.z); }
static void p(const quaternion& q) { p(q.w), p(q.x), p(q.y), p(q.z); }

static const double c45 = std::sqrt(0.5);
static const std::vector<real3> directions = {
    {1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1}, {-0.0, 0, 1},
    {c45, 0, c45}, {0, -c45, c45}, {-c45, c45, 0},
    {1e-10, 0, 1}, {0, -1e-10, -1},          // below the 1e-9 of cylinder and cone
    {1e-9, 0, 1}, {2e-9, 0, -1}, {0, -2e-9, 1},  // at and above it
    {0.6, 0, 0.8}, {0.8, 0, 0.6}, {0.6, 0, -0.8},
    {0.3, -0.4, 1.2}, {2, 3, -6}, {-20, 5, 4}, {0.01, -0.02, 0.005}};

static real3 raw(int t, const ConvexBase& s, const real3& n) {
    switch (t) {
        case 0: return GetSupportPoint_Sphere(s.Radius(), n);
        case 1: return GetSupportPoint_Ellipsoid(s.Box(), n);
        case 2: return GetSupportPoint_Box(s.Box(), n);
        case 3: return GetSupportPoint_RoundedBox(s.Rbox(), n);
        case 4: return GetSupportPoint_Cylinder(s.Box(), n);
        case 5: return GetSupportPoint_RoundedCylinder(s.Rbox(), n);
        case 6: return GetSupportPoint_Capsule(s.Capsule(), n);
        case 14: return GetSupportPoint_Cone(s.Box(), n);
        case 12: return GetSupportPoint_Triangle(s.Triangles(), n);
        case 15: return GetSupportPoint_Tetrahedron(s.TetIndex(), s.TetNodes(), n);
    }
    throw std::runtime_error("type");
}

struct Hull : public ConvexBase {
    std::vector<real3> points;
    real3 a;
    quaternion r;
    int Type() const override { return ChCollisionShape::Type::CONVEXHULL; }
    real3 A() const override { return a; }
    quaternion R() const override { return r; }
    int Size() const override { return (int)points.size(); }
    const real3* Convex() const override { return points.data(); }
};

static void support_rows() {
    const quaternion q = Normalize(quaternion(0.8, 0.3, -0.4, 0.2));
    const real3 at(0.3, -0.2, 0.5);
    for (int t : {0, 1, 2, 3, 4, 5, 6, 14}) {
        real3 d(0.3, 0.4, 0.5);
        if (t == 4 || t == 5)
            d = real3(0.3, 0.3, 0.5);
        if (t == 14)
            d = real3(0.6, 0.6, 0.4);  // apex threshold at n.z / |n| = 0.6
        ConvexShapeCustom s(t, at, q, d, 0.05);
        int i = 0;
        for (const real3& n : directions) {
            const real e = i++ % 2 ? 0.01 : 0;
            std::cout << 1;
            p(t), p(d), p(0.05), p(at), p(q), p(e), p(n);
            p(raw(t, s, n)), p(SupportVertNoMargin(&s, n, e)), p(TransformSupportVert(&s, n, e));
            std::cout << '\n';
        }
    }
    real3 points[5] = {{0.1, 0.2, -0.3}, {0.9, -0.1, 0.1}, {-0.2, 0.8, 0.2}, {0.1, 0.1, 0.9}, {0.1, 0.2, -0.3}};
    for (int t : {7, 12, 15}) {
        Hull hull;
        hull.points.assign(points, points + 5);
        hull.a = at;
        hull.r = q;
        ConvexShapeTriangle tri(points[0], points[1], points[2]);
        ConvexShapeTetrahedron tet(_make_uvec4(0, 1, 2, 3), points);
        const ConvexBase& s = t == 7 ? (const ConvexBase&)hull : t == 12 ? (const ConvexBase&)tri : (const ConvexBase&)tet;
        const int count = t == 7 ? 5 : t == 12 ? 3 : 4;
        int i = 0;
        for (const real3& n : directions) {
            const real e = i++ % 2 ? 0.01 : 0;
            std::cout << 2;
            p(t), p(count);
            for (int k = 0; k < count; k++)
                p(points[k]);
            p(s.A()), p(s.R()), p(e), p(n);
            p(t == 7 ? GetSupportPoint_Convex(s.Size(), s.Convex(), n) : raw(t, s, n));
            p(TransformSupportVert(&s, n, e));
            p(t == 7 ? GetCenter_Convex(5, points) : t == 12 ? GetCenter_Triangle(points) : GetCenter_Tetrahedron(tet.TetIndex(), points));
            std::cout << '\n';
        }
    }
    for (int t = 0; t < 3; t++)
        for (const real3& n : directions) {
            const real3 d(0.3, 0.4, 0.5);
            const real3 r = t == 0 ? GetSupportPoint_Plane(d, n) : t == 1 ? GetSupportPoint_Disk(d.x, n) : GetSupportPoint_Rect(d, n);
            const bool ok = std::isfinite(r.x) && std::isfinite(r.y) && std::isfinite(r.z);
            std::cout << 3;
            p(t), p(d), p(n), p(ok), p(ok ? r : real3(0));
            std::cout << '\n';
        }
}

static void geometry_rows() {
    for (uint h : {0u, 1u, 4u, 5u, 19u, 20u, 59u, 60u, 119u, 1000u}) {
        const vec3 bins(5, 4, 3);
        const vec3 c = Hash_Decode(h, bins);
        std::cout << 0;
        p(h), p(5), p(4), p(3), p(c.x), p(c.y), p(c.z);
        std::cout << '\n';
    }
    const real3 A(0, 0, 0), B(2, 0, 0), C(0.5, 1.5, 0);
    std::vector<real3> at = {{-1, -1, 0.5}, {3, -0.2, 0.1}, {0.4, 3, -0.2}, {0.7, -1, 0.3}, {-1, 0.7, 0.2}, {2, 1.5, 0.4},
                             {0.7, 0.4, 0.6}, {0.7, 0.4, 0}, {1, 0, 0}, {0, 0, 0}, {2, 0, 1}, {0.5, 1.5, -1}};
    for (int i = 0; i < 28; i++)
        at.push_back(real3(range(-1, 3), range(-1, 2.5), range(-1, 1)));
    for (const real3& P : at) {
        real3 res, b;
        const bool edge = snap_to_triangle_bary(A, B, C, P, res, b);
        std::cout << 4;
        p(A), p(B), p(C), p(P), p(edge), p(res), p(b);
        std::cout << '\n';
    }
    const real3 nodes[5] = {{9, 9, 9}, {0, 0, 0}, {1, 0.1, 0}, {0.2, 1.1, 0}, {0.3, 0.2, 1}};
    const uvec4 T = _make_uvec4(1, 2, 3, 4);
    for (int i = 0; i < 40; i++) {
        const real3 P(range(-0.5, 1.2), range(-0.5, 1.2), range(-0.5, 1.2));
        int face = -1;
        real3 cb;
        FindTriIndex(P, T, nodes, face, cb);
        std::cout << 5;
        p(P);
        for (const real3& n : nodes)
            p(n);
        p(1), p(2), p(3), p(4), p(face), p(cb);
        std::cout << '\n';
    }
    for (uint code : {1u, 2u, 4u})
        for (const real3& n : {real3(1, 2, 3), real3(-1, -2, -3), real3(0, 0, 0)}) {
            std::cout << 6;
            p(n), p(code), p(get_face_normal(n, code));
            std::cout << '\n';
        }
    for (const real3& n : directions) {
        const real3 h(0.3, 0.4, 0.5);
        std::cout << 7;
        p(h), p(n), p(box_closest_corner(h, n));
        std::cout << '\n';
    }
}

static void leaf_rows() {
    for (int scene = 0; scene < 6; scene++) {
        auto data = std::make_shared<ChCollisionData>(true);
        const int bodies = 24;
        std::vector<char> active(bodies, 1), collide(bodies, 1);
        for (int b = 0; b < bodies; b++) {
            std::cout << 8;
            p(scene), p(1), p(b), p(1), p(1);
            std::cout << '\n';
        }
        for (int s = 0; s < bodies; s++) {
            const real3 c(range(0, 4), range(0, 4), range(0, 2)), h(range(0.05, 0.9), range(0.05, 0.9), range(0.05, 0.6));
            data->aabb_min.push_back(c - h);
            data->aabb_max.push_back(c + h);
            data->shape_data.id_rigid.push_back(s);
            data->shape_data.fam_rigid.push_back(short2{1, 0x7fff});
            std::cout << 8;
            p(scene), p(0), p(s), p(s), p(1), p(0x7fff), p(c - h), p(c + h);
            std::cout << '\n';
        }
        data->num_rigid_shapes = bodies;
        data->state_data.num_rigid_bodies = bodies;
        data->state_data.active_rigid = &active;
        data->state_data.collide_rigid = &collide;
        ChBroadphase broad;
        broad.cd_data = data;
        const vec3 bins(scene % 3 + 1, 2, 2);
        broad.grid_type = ChBroadphase::GridType::FIXED_RESOLUTION;
        broad.grid_resolution = bins;
        broad.Process();
        std::cout << 8;
        p(scene), p(2), p(0), p(bins.x), p(bins.y), p(bins.z);
        std::cout << '\n';
        const real density = scene < 3 ? 2 : 9;
        const uint n = data->num_active_bins;
        std::vector<uint> leaves(n), hits(n);
        for (uint i = 0; i < n; i++) {
            f_TL_Count_Leaves(i, density, data->bin_size, data->bin_start_index, leaves);
            f_TL_Count_AABB_Leaf_Intersection(i, density, data->bin_size, data->bins_per_axis, data->bin_start_index, data->bin_active,
                                              data->bin_aabb_number, data->aabb_min, data->aabb_max, hits);
        }
        std::vector<uint> first(n + 1), offset(n + 1);
        std::partial_sum(leaves.begin(), leaves.end(), first.begin() + 1);
        std::partial_sum(hits.begin(), hits.end(), offset.begin() + 1);
        std::vector<uint> number(offset[n]), shape(offset[n]);
        for (uint i = 0; i < n; i++)
            f_TL_Write_AABB_Leaf_Intersection(i, density, data->bin_size, data->bins_per_axis, data->bin_start_index, data->bin_active,
                                              data->bin_aabb_number, data->aabb_min, data->aabb_max, offset, first, number, shape);
        std::cout << 8;
        p(scene), p(3), p(density), p(n);
        for (uint x : leaves)
            p(x);
        for (uint x : hits)
            p(x);
        p(offset[n]);
        for (uint x : number)
            p(x);
        for (uint x : shape)
            p(x);
        std::cout << '\n';
        data->state_data.active_rigid = nullptr;
        data->state_data.collide_rigid = nullptr;
    }
}

int main() {
    std::cout << std::setprecision(17);
    geometry_rows();
    support_rows();
    leaf_rows();
}
CPP
openmp=()
case "$(setting CH_ENABLE_OPENMP)" in ON | TRUE | 1) openmp=(-fopenmp) ;; esac
"$compiler" -std=c++17 -O2 -DNDEBUG -ffp-contract=off "${openmp[@]}" -DTHRUST_DEVICE_SYSTEM=THRUST_DEVICE_SYSTEM_CPP \
    -DTHRUST_HOST_SYSTEM=THRUST_HOST_SYSTEM_CPP -I"$root/src" -I"$build" -isystem "$eigen" -I"$tmp" \
    "$tmp/reference.cpp" "$root/src/chrono/collision/multicore/"{ChBroadphase,ChCollisionUtilsBroadphase,ChCollisionUtilsMPR}.cpp \
    "$root/src/chrono/multicore_math/"{real2,real3,real4,matrix,vec3}.cpp \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
OMP_NUM_THREADS=1 "$tmp/reference" >"$out/collision-utils.csv"
