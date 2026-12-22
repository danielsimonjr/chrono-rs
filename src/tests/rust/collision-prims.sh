#!/usr/bin/env bash
# bash collision-prims.sh BUILD OUT (writes collision-prims.csv and collision-mpr.csv)
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/collision-prims.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
# ChNarrowphase::PRIMSCollision on every pair of primitive shapes, in both
# orders. Row: case, edge radius, separation, then for shapes A and B the
# type, position (3), rotation (w x y z), dimensions (3), sweep radius and
# the triangle vertices (9, zero unless a triangle); then the return flag,
# the contact count and per contact the normal, point on A, point on B,
# depth and effective radius.
cat >"$tmp/reference.cpp" <<'CPP'
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <vector>
#include "chrono/collision/multicore/ChNarrowphase.h"
#include "chrono/collision/multicore/ChConvexShape.h"
using namespace chrono;
typedef ChCollisionShape::Type T;

struct Shape {
    int type;
    real3 p;
    quaternion q;
    real3 d;
    real r;
    real3 v[3];
};

static unsigned long long seed = 88172645463325252ull;
static double uniform() {
    seed ^= seed << 13;
    seed ^= seed >> 7;
    seed ^= seed << 17;
    return (seed >> 11) * (1.0 / 9007199254740992.0);
}
static double range(double a, double b) { return a + (b - a) * uniform(); }

static quaternion axis_angle(double angle, real3 axis) {
    double s = std::sin(angle / 2) / std::sqrt(Dot(axis, axis));
    return quaternion(std::cos(angle / 2), axis.x * s, axis.y * s, axis.z * s);
}

// Identity, quarter turns, small tilts, then arbitrary rotations.
static quaternion pick_rotation() {
    int k = (int)(uniform() * 6);
    if (k == 0)
        return quaternion(1, 0, 0, 0);
    if (k == 1) {
        int a = (int)(uniform() * 3);
        real3 ax(a == 0 ? 1 : 0, a == 1 ? 1 : 0, a == 2 ? 1 : 0);
        return axis_angle(CH_PI_2 * (1 + (int)(uniform() * 3)), ax);
    }
    if (k == 2)
        return axis_angle(range(-0.02, 0.02), real3(range(-1, 1), range(-1, 1), range(-1, 1)));
    quaternion q(range(-1, 1), range(-1, 1), range(-1, 1), range(-1, 1));
    double n = std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
    return quaternion(q.w / n, q.x / n, q.y / n, q.z / n);
}

static Shape make(int type, real3 p, quaternion q) {
    Shape s{type, p, q, real3(0), 0, {real3(0), real3(0), real3(0)}};
    switch (type) {
        case T::SPHERE:
            s.d = real3(range(0.1, 0.6), 0, 0);
            break;
        case T::CAPSULE:
            s.d = real3(range(0.1, 0.4), range(0.0, 0.7), 0);
            break;
        case T::CYLINDER:
            s.d = real3(range(0.1, 0.6), 0, range(0.05, 0.7));
            s.d.y = s.d.x;
            break;
        case T::ROUNDEDCYL:
            s.d = real3(range(0.2, 0.6), 0, range(0.2, 0.7));
            s.d.y = s.d.x;
            s.r = range(0.02, 0.15);
            break;
        case T::BOX:
            s.d = real3(range(0.1, 0.6), range(0.1, 0.6), range(0.1, 0.6));
            break;
        case T::ROUNDEDBOX:
            s.d = real3(range(0.2, 0.6), range(0.2, 0.6), range(0.2, 0.6));
            s.r = range(0.02, 0.15);
            break;
        case T::TRIANGLE:
            for (int i = 0; i < 3; i++)
                s.v[i] = p + Rotate(real3(range(-0.8, 0.8), range(-0.8, 0.8), range(-0.1, 0.1)), q);
            break;
        default:
            s.d = real3(range(0.1, 0.6), range(0.1, 0.6), range(0.1, 0.6));
            break;
    }
    return s;
}

static ConvexBase* base(Shape& s) {
    if (s.type == T::TRIANGLE)
        return new ConvexShapeTriangle(s.v[0], s.v[1], s.v[2]);
    return new ConvexShapeCustom(s.type, s.p, s.q, s.d, s.r);
}

static void put(real3 v) { std::cout << ',' << v.x << ',' << v.y << ',' << v.z; }
static void put(const Shape& s) {
    std::cout << ',' << s.type;
    put(s.p);
    std::cout << ',' << s.q.w << ',' << s.q.x << ',' << s.q.y << ',' << s.q.z;
    put(s.d);
    std::cout << ',' << s.r;
    for (int i = 0; i < 3; i++)
        put(s.v[i]);
}

static int id = 0;
static void run(Shape a, Shape b, double sep, double edge) {
    ChNarrowphase::SetDefaultEdgeRadius(edge);
    ConvexBase* A = base(a);
    ConvexBase* B = base(b);
    real3 norm[32], pa[32], pb[32];
    real depth[32], erad[32];
    int nC = -1;
    bool flag = ChNarrowphase::PRIMSCollision(A, B, sep, norm, pa, pb, depth, erad, nC);
    std::cout << id++ << ',' << edge << ',' << sep;
    put(a);
    put(b);
    std::cout << ',' << (flag ? 1 : 0) << ',' << nC;
    for (int i = 0; i < nC; i++) {
        put(norm[i]);
        put(pa[i]);
        put(pb[i]);
        std::cout << ',' << depth[i] << ',' << erad[i];
    }
    std::cout << '\n';
    delete A;
    delete B;
}

static Shape fixed(int type, real3 p, quaternion q, real3 d, real r = 0) {
    Shape s{type, p, q, d, r, {real3(0), real3(0), real3(0)}};
    return s;
}
static Shape tri(real3 a, real3 b, real3 c) {
    Shape s{T::TRIANGLE, real3(0), quaternion(1, 0, 0, 0), real3(0), 0, {a, b, c}};
    return s;
}

// MPR table: case, envelope, then per shape the 21 values above, the count
// of extra points and the points (local hull points or global tetrahedron
// nodes); then the return flag and the normal, points on A and B and depth.
struct Hull : public ConvexBase {
    real3 p;
    quaternion q;
    std::vector<real3> pts;
    int Type() const override { return T::CONVEXHULL; }
    real3 A() const override { return p; }
    quaternion R() const override { return q; }
    int Size() const override { return (int)pts.size(); }
    const real3* Convex() const override { return pts.data(); }
};
struct Mpr {
    Shape s;
    std::vector<real3> extra;
};
static Mpr make_mpr(int type, real3 p, quaternion q) {
    Mpr m;
    if (type == T::CONVEXHULL || type == T::TETRAHEDRON) {
        m.s = Shape{type, p, q, real3(0), 0, {real3(0), real3(0), real3(0)}};
        int count = type == T::TETRAHEDRON ? 4 : 4 + (int)(uniform() * 9);
        for (int i = 0; i < count; i++) {
            real3 x(range(-0.5, 0.5), range(-0.5, 0.5), range(-0.5, 0.5));
            m.extra.push_back(type == T::TETRAHEDRON ? p + Rotate(x, q) : x);
        }
        if (type == T::TETRAHEDRON) {
            m.s.p = real3(0);
            m.s.q = quaternion(1, 0, 0, 0);
        }
        return m;
    }
    m.s = make(type, p, q);
    if (type == T::ELLIPSOID)
        m.s.d = real3(range(0.1, 0.5), range(0.1, 0.5), range(0.1, 0.5));
    if (type == T::CONE)
        m.s.d = real3(range(0.1, 0.5), 0, range(0.1, 0.5));
    return m;
}
static ConvexBase* mpr_base(Mpr& m, real3* nodes) {
    if (m.s.type == T::CONVEXHULL) {
        Hull* h = new Hull();
        h->p = m.s.p;
        h->q = m.s.q;
        h->pts = m.extra;
        return h;
    }
    if (m.s.type == T::TETRAHEDRON) {
        for (int i = 0; i < 4; i++)
            nodes[i] = m.extra[i];
        return new ConvexShapeTetrahedron(_make_uvec4(0, 1, 2, 3), nodes);
    }
    return base(m.s);
}
static void put_mpr(std::ostream& o, const Mpr& m) {
    std::ostringstream text;
    text << std::setprecision(17);
    std::streambuf* old = std::cout.rdbuf(text.rdbuf());
    put(m.s);
    std::cout.rdbuf(old);
    o << text.str() << ',' << m.extra.size();
    for (auto& x : m.extra)
        o << ',' << x.x << ',' << x.y << ',' << x.z;
}
static int mpr_id = 0;
static void run_mpr(std::ostream& o, Mpr a, Mpr b, double envelope) {
    real3 na[4], nb[4];
    ConvexBase* A = mpr_base(a, na);
    ConvexBase* B = mpr_base(b, nb);
    real3 n(0), pa(0), pb(0);
    real depth = 0;
    bool flag = ChNarrowphase::MPRCollision(A, B, envelope, n, pa, pb, depth);
    o << mpr_id++ << ',' << envelope;
    put_mpr(o, a);
    put_mpr(o, b);
    o << ',' << (flag ? 1 : 0);
    if (flag)
        o << ',' << n.x << ',' << n.y << ',' << n.z << ',' << pa.x << ',' << pa.y << ',' << pa.z << ',' << pb.x << ','
          << pb.y << ',' << pb.z << ',' << depth;
    o << '\n';
    delete A;
    delete B;
}
static void mpr_table(std::ostream& o) {
    o << std::setprecision(17);
    const int types[] = {T::SPHERE,     T::ELLIPSOID,  T::BOX,        T::CYLINDER, T::CONE,       T::CAPSULE,
                         T::ROUNDEDBOX, T::ROUNDEDCYL, T::CONVEXHULL, T::TRIANGLE, T::TETRAHEDRON};
    const quaternion I(1, 0, 0, 0);
    // Coincident centers (portal cases 1 and 2), then exact sphere touch.
    run_mpr(o, make_mpr(T::SPHERE, real3(0), I), make_mpr(T::SPHERE, real3(0), I), 0);
    run_mpr(o, make_mpr(T::BOX, real3(0), I), make_mpr(T::BOX, real3(0), I), 0.01);
    run_mpr(o, make_mpr(T::SPHERE, real3(0), I), make_mpr(T::CYLINDER, real3(0), I), 0.02);
    for (int ta : types) {
        for (int tb : types) {
            for (int k = 0; k < 7; k++) {
                Mpr a = make_mpr(ta, real3(0), pick_rotation());
                real3 dir(range(-1, 1), range(-1, 1), range(-1, 1));
                double l = range(0.1, 1.0);
                Mpr b = make_mpr(tb, real3(dir.x * l, dir.y * l, dir.z * l), pick_rotation());
                run_mpr(o, a, b, k % 3 == 0 ? 0 : range(0, 0.05));
            }
        }
    }
    // Spheres touching exactly on the line of centers (portal case 1), then
    // with an envelope (case 2), and a sphere touching a box face.
    Mpr s1{fixed(T::SPHERE, real3(0), I, real3(0.5, 0, 0)), {}};
    Mpr s2{fixed(T::SPHERE, real3(1, 0, 0), I, real3(0.5, 0, 0)), {}};
    run_mpr(o, s1, s2, 0);
    run_mpr(o, s1, s2, 0.01);
    run_mpr(o, Mpr{fixed(T::SPHERE, real3(0.25, 0, 0), I, real3(0.25, 0, 0)), {}},
            Mpr{fixed(T::BOX, real3(1, 0, 0), I, real3(0.5, 0.5, 0.5)), {}}, 0);
}

int main() {
    std::cout << std::setprecision(17);
    const quaternion I(1, 0, 0, 0);
    const double e = 0.1;
    // Hand-placed edge cases: separation, exact touch, overlap and degenerate centers.
    Shape s1 = fixed(T::SPHERE, real3(0, 0, 0), I, real3(0.5, 0, 0));
    run(s1, fixed(T::SPHERE, real3(1, 0, 0), I, real3(0.5, 0, 0)), 0, e);            // exact touch
    run(s1, fixed(T::SPHERE, real3(1, 0, 0), I, real3(0.5, 0, 0)), 0.01, e);         // touch inside separation
    run(s1, fixed(T::SPHERE, real3(0.9, 0.1, 0), I, real3(0.5, 0, 0)), 0, e);        // overlap
    run(s1, fixed(T::SPHERE, real3(1.2, 0, 0), I, real3(0.5, 0, 0)), 0.1, e);        // separated beyond
    run(s1, fixed(T::SPHERE, real3(0, 0, 0), I, real3(0.3, 0, 0)), 0, e);            // coincident
    run(s1, fixed(T::SPHERE, real3(1e-6, 0, 0), I, real3(0.3, 0, 0)), 0, e);         // dist2 = 1e-12
    run(s1, fixed(T::SPHERE, real3(9.99999999e-7, 0, 0), I, real3(0.3, 0, 0)), 0, e);
    // Capsule: axis interior, clamped ends, center on axis, both orders.
    Shape c1 = fixed(T::CAPSULE, real3(0, 0, 0), I, real3(0.2, 0.5, 0));
    for (double z : {0.0, 0.5, 0.65, -0.65, 0.8}) {
        Shape s = fixed(T::SPHERE, real3(0.35, 0, z), I, real3(0.2, 0, 0));
        run(c1, s, 0, e);
        run(s, c1, 0.05, e);
    }
    run(c1, fixed(T::SPHERE, real3(0, 0, 0.3), I, real3(0.2, 0, 0)), 0, e);
    run(c1, fixed(T::SPHERE, real3(1e-6, 0, 0.3), I, real3(0.2, 0, 0)), 0, e);
    // Cylinder codes 0 (inside), 1 (cap), 2 (side), 3 (rim).
    Shape y1 = fixed(T::CYLINDER, real3(0, 0, 0), I, real3(0.4, 0.4, 0.3));
    for (real3 p : {real3(0.1, 0, 0), real3(0.1, 0.1, 0.45), real3(0.55, 0, 0.1), real3(0.5, 0, 0.4),
                    real3(0.4, 0, 0.3), real3(0, 0.6, -0.1)}) {
        Shape s = fixed(T::SPHERE, p, I, real3(0.2, 0, 0));
        run(y1, s, 0, e);
        run(s, y1, 0.02, 0.05);
    }
    Shape rc = fixed(T::ROUNDEDCYL, real3(0, 0, 0), I, real3(0.4, 0.4, 0.3), 0.1);
    for (real3 p : {real3(0.1, 0, 0), real3(0.1, 0.1, 0.45), real3(0.55, 0, 0.1), real3(0.5, 0, 0.4),
                    real3(0.3, 0, 0.2)}) {
        Shape s = fixed(T::SPHERE, p, I, real3(0.2, 0, 0));
        run(rc, s, 0, e);
        run(s, rc, 0.02, e);
    }
    // Box codes: interior, faces, edges, corner, exact touch.
    Shape b1 = fixed(T::BOX, real3(0, 0, 0), I, real3(0.5, 0.4, 0.3));
    for (real3 p : {real3(0.1, 0, 0), real3(0.6, 0, 0), real3(0, 0.55, 0), real3(0, 0, 0.45), real3(0.6, 0.5, 0),
                    real3(0.6, 0.5, 0.4), real3(0.7, 0, 0), real3(0.5, 0.1, 0.1)}) {
        Shape s = fixed(T::SPHERE, p, I, real3(0.2, 0, 0));
        run(b1, s, 0, e);
        run(s, b1, 0.03, 0.2);
    }
    Shape rb = fixed(T::ROUNDEDBOX, real3(0, 0, 0), I, real3(0.5, 0.4, 0.3), 0.1);
    for (real3 p : {real3(0.1, 0, 0), real3(0.6, 0, 0), real3(0.55, 0.45, 0), real3(0.5, 0.4, 0.35),
                    real3(0.4, 0.3, 0.2)}) {
        Shape s = fixed(T::SPHERE, p, I, real3(0.2, 0, 0));
        run(rb, s, 0, e);
        run(s, rb, 0.03, e);
    }
    // Triangle: face, edge, vertex, below the plane, in the plane.
    Shape t1 = tri(real3(0, 0, 0), real3(1, 0, 0), real3(0, 1, 0));
    for (real3 p : {real3(0.2, 0.2, 0.1), real3(0.5, -0.1, 0.1), real3(-0.1, -0.1, 0.1), real3(0.2, 0.2, -0.1),
                    real3(0.2, 0.2, 0), real3(1.1, 0.1, 0.05), real3(0.2, 0.2, 0.25)}) {
        Shape s = fixed(T::SPHERE, p, I, real3(0.2, 0, 0));
        run(t1, s, 0, e);
        run(s, t1, 0.06, e);
    }
    // Parallel capsules: overlapping axes, disjoint axes above and below, both lateral signs.
    for (double z : {0.3, 1.4, -1.4}) {
        for (double y : {0.2, -0.2, 0.0}) {
            Shape c2 = fixed(T::CAPSULE, real3(0.1, y, z), I, real3(0.15, 0.5, 0));
            run(c1, c2, 0.1, e);
        }
    }
    run(c1, fixed(T::CAPSULE, real3(0.1, 0.1, 0.2), axis_angle(CH_PI, real3(1, 0, 0)), real3(0.15, 0.5, 0)), 0, e);
    run(c1, fixed(T::CAPSULE, real3(0.2, 0, 0), axis_angle(CH_PI_2, real3(1, 0, 0)), real3(0.15, 0.5, 0)), 0, e);
    run(c1, fixed(T::CAPSULE, real3(0.2, 0, 0.9), axis_angle(1.0, real3(1, 0, 0)), real3(0.15, 0.5, 0)), 0, e);
    run(c1, fixed(T::CAPSULE, real3(0.2, 0.9, 0.2), axis_angle(1.0, real3(1, 0, 0)), real3(0.15, 0.5, 0)), 0, e);
    // Box and capsule: axis parallel to faces, crossing, end caps.
    for (quaternion q : {I, axis_angle(CH_PI_2, real3(0, 1, 0)), axis_angle(CH_PI_2, real3(1, 0, 0)),
                         axis_angle(0.7, real3(1, 1, 0))}) {
        for (real3 p : {real3(0.6, 0, 0), real3(0, 0.5, 0.2), real3(0, 0, 0.9), real3(0.6, 0.5, 0.0)}) {
            Shape c = fixed(T::CAPSULE, p, q, real3(0.15, 0.4, 0));
            run(b1, c, 0.02, e);
            run(c, b1, 0, e);
        }
    }
    // Box pairs: face to face (stacked, offset, rotated about the normal), edge to edge, corner to face.
    Shape bb = fixed(T::BOX, real3(0, 0, 0), I, real3(0.5, 0.5, 0.25));
    for (real3 p : {real3(0, 0, 0.45), real3(0.3, 0.2, 0.48), real3(0.3, 0.2, 0.52), real3(0.9, 0, 0.45),
                    real3(0, 0, 0.5)}) {
        run(bb, fixed(T::BOX, p, I, real3(0.3, 0.3, 0.25)), 0.04, e);
        run(bb, fixed(T::BOX, p, axis_angle(0.4, real3(0, 0, 1)), real3(0.3, 0.3, 0.25)), 0.04, e);
    }
    // Equal faces turned about their common normal: more contacts than the eight slots reserved per box pair.
    for (double angle : {0.4, CH_PI_4}) {
        run(bb, fixed(T::BOX, real3(0.1, 0.05, 0.48), axis_angle(angle, real3(0, 0, 1)), real3(0.5, 0.5, 0.25)), 0.04, e);
        run(bb, fixed(T::BOX, real3(0, 0, 0.48), axis_angle(angle, real3(0, 0, 1)), real3(0.5, 0.5, 0.25)), 0.04, e);
    }
    {
        quaternion qx = axis_angle(CH_PI_4, real3(1, 0, 0));
        quaternion qy = axis_angle(CH_PI_4, real3(0, 1, 0));
        double h = 0.25 * std::sqrt(2.0);
        for (double gap : {-0.02, 0.0, 0.01, 0.05}) {
            run(fixed(T::BOX, real3(0, 0, 0), qx, real3(1, 0.25, 0.25)),
                fixed(T::BOX, real3(0.1, 0.05, 2 * h + gap), qy, real3(0.25, 1, 0.25)), 0.03, e);
            run(fixed(T::BOX, real3(0, 0, 0), I, real3(0.5, 0.5, 0.5)),
                fixed(T::BOX, real3(0.05, 0, 0.5 + 0.25 * std::sqrt(3.0) + gap),
                      axis_angle(std::atan(std::sqrt(2.0)), real3(1, -1, 0)),
                      real3(0.25, 0.25, 0.25)),
                0.03, e);
            run(fixed(T::BOX, real3(0, 0, 0), I, real3(0.5, 0.5, 0.5)),
                fixed(T::BOX, real3(0.1, 0.05, 0.5 + h + gap), qx, real3(0.25, 0.25, 0.25)), 0.03, e);
        }
    }
    // Box and triangle.
    for (double z : {0.25, 0.32, 0.4, 0.2}) {
        Shape t = tri(real3(-0.3, -0.3, z), real3(0.9, -0.2, z), real3(-0.1, 0.8, z));
        run(b1, t, 0.05, e);
        run(t, b1, 0.05, e);
        Shape u = tri(real3(-0.2, -0.2, z + 0.1), real3(0.2, -0.2, z - 0.15), real3(0.0, 0.3, z));
        run(b1, u, 0.05, e);
    }
    // Pairs without a PRIMS routine.
    run(fixed(T::ELLIPSOID, real3(0, 0, 0), I, real3(0.3, 0.2, 0.1)), s1, 0, e);
    run(y1, fixed(T::CYLINDER, real3(0.1, 0, 0), I, real3(0.3, 0.3, 0.2)), 0, e);
    run(b1, rb, 0, e);

    // Random poses for every handled ordered pair.
    const int pairs[][2] = {{T::SPHERE, T::SPHERE},     {T::CAPSULE, T::SPHERE},    {T::SPHERE, T::CAPSULE},
                            {T::CYLINDER, T::SPHERE},   {T::SPHERE, T::CYLINDER},   {T::ROUNDEDCYL, T::SPHERE},
                            {T::SPHERE, T::ROUNDEDCYL}, {T::BOX, T::SPHERE},        {T::SPHERE, T::BOX},
                            {T::ROUNDEDBOX, T::SPHERE}, {T::SPHERE, T::ROUNDEDBOX}, {T::TRIANGLE, T::SPHERE},
                            {T::SPHERE, T::TRIANGLE},   {T::CAPSULE, T::CAPSULE},   {T::BOX, T::CAPSULE},
                            {T::CAPSULE, T::BOX},       {T::BOX, T::BOX},           {T::BOX, T::TRIANGLE},
                            {T::TRIANGLE, T::BOX}};
    for (auto& pr : pairs) {
        for (int k = 0; k < 48; k++) {
            Shape a = make(pr[0], real3(0, 0, 0), pick_rotation());
            real3 dir(range(-1, 1), range(-1, 1), range(-1, 1));
            double l = range(0.2, 0.9);
            Shape b = make(pr[1], real3(dir.x * l, dir.y * l, dir.z * l), pick_rotation());
            double sep = (k % 3 == 0) ? 0 : range(0, 0.1);
            run(a, b, sep, k % 4 == 0 ? 0.05 : 0.1);
        }
    }
    // Fixed poses after the random ones, so that earlier rows keep their
    // values. A turned box near the vertical edge of a box, in both orders, at
    // three distances along the diagonal of the edge: each row gives one
    // edge-to-edge contact (an edge of the turned box across that edge).
    {
        Shape a = fixed(T::BOX, real3(0, 0, 0), I, real3(0.5, 0.4, 0.3));
        quaternion q = axis_angle(0.7, real3(1, 2, 3));
        for (double d : {0.12, 0.17, 0.22}) {
            double t = d / std::sqrt(2.0);
            Shape b = fixed(T::BOX, real3(0.5 + t, 0.4 + t, 0.05), q, real3(0.2, 0.25, 0.15));
            run(a, b, 0.02, e);
            run(b, a, 0.02, e);
        }
    }
    // A large triangle facing (1, 1, 1) below the lower corner of a cube: the
    // triangle plane is the only separating axis (overlap 0.95 - 1.0 < 0),
    // then a corner within the separation (height 0.9 - 0.87 < 0.05).
    {
        real3 n = Normalize(real3(1, 1, 1));
        real3 u = Normalize(real3(1, -1, 0));
        real3 w = Cross(n, u);
        Shape cube = fixed(T::BOX, real3(0, 0, 0), I, real3(0.5, 0.5, 0.5));
        for (double h : {1.0, 0.9}) {
            real3 c = -h * n;
            Shape t = tri(c - 3 * u - 3 * w, c + 3 * u - 3 * w, c + 3 * w);
            run(cube, t, 0.05, e);
            run(t, cube, 0.05, e);
        }
    }
    std::ofstream mpr(getenv("MPR_OUT"));
    mpr_table(mpr);
    return 0;
}
CPP
# Chrono_core holds the multicore sources only when Thrust is found, so the
# PRIMS sources and their vector algebra are compiled here, unchanged, with
# a stand-in for the Thrust header that keeps only its multicore includes.
mkdir -p "$tmp/shim/chrono/multicore_math"
printf '#include "chrono/multicore_math/types.h"\n#include "chrono/multicore_math/utility.h"\n' >"$tmp/shim/chrono/multicore_math/thrust.h"
"$compiler" -std=c++17 -O2 -DNDEBUG -ffp-contract=off -I"$tmp/shim" -I"$root/src" -I"$build" -isystem "$eigen" \
    "$tmp/reference.cpp" "$root/src/chrono/collision/multicore/"{ChNarrowphasePRIMS,ChCollisionUtilsPRIMS,ChNarrowphaseMPR,ChCollisionUtilsMPR}.cpp \
    "$root/src/chrono/multicore_math/"{real2,real3,real4,matrix}.cpp \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
MPR_OUT="$out/collision-mpr.csv" "$tmp/reference" >"$out/collision-prims.csv"
