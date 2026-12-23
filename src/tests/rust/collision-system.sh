#!/usr/bin/env bash
# bash collision-system.sh BUILD OUT
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/collision-system.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
# ChCollisionSystemMulticore inside a ChSystemNSC (ComputeCollisions): shape
# storage of ChCollisionModelMulticore, AABBs, grid broadphase, the MPR,
# PRIMS and hybrid narrowphase, the active bounding box and ChRayTest.
# Seven scenes: 0-2 the same cluster of 30 shapes of every multicore type on
# 12 bodies with the hybrid, MPR and PRIMS algorithms; 3 the cluster with
# fixed bodies, a family mask, an active bounding box and a density grid;
# 4 a box rotated 45 degrees on a box (eight edge crossings) with a ball on
# top, a ball, a capsule and a cylinder on a mesh floor; 5 the cluster after SetBroadphaseGridSize; 6 a
# capsule and a convex hull offset on rotated bodies. Rows:
#   scene,0,body,pos,quat,active,collide
#   scene,1,body,group,mask,type,pos,quat,count,parameters (one shape)
#   scene,2,algorithm,envelope,grid type,p1,p2,p3,active box,min,max
#   scene,3,shape,aabb min,aabb max (offset by the grid origin, as stored)
#   scene,4,bins,bin size,origin,top,pair count,pairs
#   scene,5,active flag of each body after the active box
#   scene,6,body1,body2,shape1,shape2,normal,point1,point2,depth,radius
#   scene,7,start,end,hit,shape,body,point,normal,t,distance (ChRayTest)
# Shape types: 0 sphere r; 1 ellipsoid semi-axes; 2 box half-lengths;
# 3 rounded box half-lengths, sweep; 4 cylinder r, h; 5 rounded cylinder r,
# h, sweep; 6 capsule r, h; 7 hull points; 8 mesh triangles; 12 triangle;
# 14 cone r, h. The Thrust CPP backend runs serially.
cat >"$tmp/reference.cpp" <<'CPP'
#include <cmath>
#include <iomanip>
#include <iostream>
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChBody.h"
#include "chrono/collision/ChCollisionShapes.h"
#include "chrono/geometry/ChTriangleMeshSoup.h"
#include "chrono/collision/multicore/ChCollisionSystemMulticore.h"
#include "chrono/collision/multicore/ChRayTest.h"
using namespace chrono;

struct Probe : public ChCollisionSystemMulticore {
    std::shared_ptr<ChCollisionData> data() { return cd_data; }
};

static unsigned long long seed;
static double uniform() {
    seed ^= seed << 13;
    seed ^= seed >> 7;
    seed ^= seed << 17;
    return (seed >> 11) * (1.0 / 9007199254740992.0);
}
static double range(double a, double b) { return a + (b - a) * uniform(); }
static ChQuaterniond quat() {
    ChQuaterniond q(range(-1, 1), range(-1, 1), range(-1, 1), range(-1, 1));
    q.Normalize();
    return q;
}
static void v3(const ChVector3d& v) { std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z(); }
static void r3(const real3& v) { std::cout << ',' << v.x << ',' << v.y << ',' << v.z; }
static void q4(const ChQuaterniond& q) { std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3(); }

struct Scene {
    int id;
    ChSystemNSC sys;
    std::shared_ptr<Probe> probe;
    std::shared_ptr<ChContactMaterialNSC> mat = chrono_types::make_shared<ChContactMaterialNSC>();
    Scene(int i) : id(i) {
        probe = chrono_types::make_shared<Probe>();
        sys.SetCollisionSystem(probe);
    }
    std::shared_ptr<ChBody> body(const ChVector3d& p, const ChQuaterniond& q, bool fixed = false) {
        auto b = chrono_types::make_shared<ChBody>();
        b->SetPos(p);
        b->SetRot(q);
        b->SetFixed(fixed);
        b->AddCollisionModel(chrono_types::make_shared<ChCollisionModel>());
        b->EnableCollision(true);
        sys.AddBody(b);
        return b;
    }
    void head(int b, std::shared_ptr<ChBody> body, int type, const ChVector3d& p, const ChQuaterniond& q, int n) {
        std::cout << id << ",1," << b << ',' << body->GetCollisionModel()->GetFamilyGroup() << ','
                  << body->GetCollisionModel()->GetFamilyMask() << ',' << type;
        v3(p);
        q4(q);
        std::cout << ',' << n;
    }
    // Add a shape of the given type with random size; print its row.
    void shape(int b, std::shared_ptr<ChBody> body, int type, const ChVector3d& p, const ChQuaterniond& q) {
        ChFrame<> f(p, q);
        std::shared_ptr<ChCollisionShape> s;
        if (type == 0) {
            double r = range(0.1, 0.2);
            s = chrono_types::make_shared<ChCollisionShapeSphere>(mat, r);
            head(b, body, type, p, q, 1);
            std::cout << ',' << r;
        } else if (type == 1 || type == 2 || type == 3) {
            ChVector3d h(range(0.08, 0.2), range(0.08, 0.2), range(0.08, 0.2));
            double sw = range(0.02, 0.05);
            if (type == 1)
                s = chrono_types::make_shared<ChCollisionShapeEllipsoid>(mat, 2.0 * h);
            else if (type == 2)
                s = chrono_types::make_shared<ChCollisionShapeBox>(mat, 2.0 * h);
            else
                s = chrono_types::make_shared<ChCollisionShapeRoundedBox>(mat, 2.0 * h, sw);
            head(b, body, type, p, q, type == 3 ? 4 : 3);
            v3(h);
            if (type == 3)
                std::cout << ',' << sw;
        } else if (type == 4 || type == 5 || type == 6 || type == 14) {
            double r = range(0.06, 0.15), h = range(0.1, 0.4), sw = range(0.01, 0.04);
            if (type == 4)
                s = chrono_types::make_shared<ChCollisionShapeCylinder>(mat, r, h);
            else if (type == 5)
                s = chrono_types::make_shared<ChCollisionShapeRoundedCylinder>(mat, r, h, sw);
            else if (type == 6)
                s = chrono_types::make_shared<ChCollisionShapeCapsule>(mat, r, h);
            else
                s = chrono_types::make_shared<ChCollisionShapeCone>(mat, r, h);
            head(b, body, type, p, q, type == 5 ? 3 : 2);
            std::cout << ',' << r << ',' << h;
            if (type == 5)
                std::cout << ',' << sw;
        } else if (type == 7) {
            std::vector<ChVector3d> pts;
            for (int i = 0; i < 8; i++)
                pts.push_back(ChVector3d(range(-0.15, 0.15), range(-0.15, 0.15), range(-0.15, 0.15)));
            s = chrono_types::make_shared<ChCollisionShapeConvexHull>(mat, pts);
            head(b, body, type, p, q, 24);
            for (auto& x : pts)
                v3(x);
        } else if (type == 12) {
            ChVector3d a(range(-0.3, 0.3), range(-0.3, 0.3), 0), c(range(-0.3, 0.3), range(-0.3, 0.3), 0);
            ChVector3d d(range(-0.3, 0.3), range(-0.3, 0.3), range(-0.05, 0.05));
            if (Vcross(c - a, d - a).z() < 0)
                std::swap(c, d);
            s = chrono_types::make_shared<ChCollisionShapeTriangle>(mat, a, c, d);
            head(b, body, type, p, q, 9);
            v3(a);
            v3(c);
            v3(d);
        }
        body->AddCollisionShape(s, f);
        std::cout << '\n';
    }
    void mesh(int b, std::shared_ptr<ChBody> body, const std::vector<ChVector3d>& v, const ChVector3d& p,
              const ChQuaterniond& q) {
        auto soup = chrono_types::make_shared<ChTriangleMeshSoup>();
        for (size_t i = 0; i < v.size(); i += 3)
            soup->AddTriangle(v[i], v[i + 1], v[i + 2]);
        auto s = chrono_types::make_shared<ChCollisionShapeTriangleMesh>(mat, soup, false, false, 0.0);
        body->AddCollisionShape(s, ChFrame<>(p, q));
        head(b, body, 8, p, q, (int)v.size() * 3);
        for (auto& x : v)
            v3(x);
        std::cout << '\n';
    }
    void run(int algorithm, double envelope, int grid, ChVector3d par, bool box, ChVector3d bmin, ChVector3d bmax) {
        probe->SetEnvelope(envelope);
        probe->SetNarrowphaseAlgorithm(ChNarrowphase::Algorithm(algorithm));
        if (grid == 0)
            probe->SetBroadphaseGridResolution(ChVector3i((int)par.x(), (int)par.y(), (int)par.z()));
        else if (grid == 1)
            probe->SetBroadphaseGridSize(par);
        else
            probe->SetBroadphaseGridDensity(par.x());
        if (box)
            probe->EnableActiveBoundingBox(bmin, bmax);
        int i = 0;
        for (auto& b : sys.GetBodies()) {
            std::cout << id << ",0," << i++;
            v3(b->GetPos());
            q4(b->GetRot());
            std::cout << ',' << b->IsActive() << ',' << b->IsCollisionEnabled() << '\n';
        }
        std::cout << id << ",2," << algorithm << ',' << envelope << ',' << grid;
        v3(par);
        std::cout << ',' << box;
        v3(bmin);
        v3(bmax);
        std::cout << '\n';
        sys.ComputeCollisions();
        i = 0;
        for (auto& b : sys.GetBodies())
            if ((int)b->GetIndex() != i++)
                throw std::runtime_error("body index");
        auto d = probe->data();
        for (uint s = 0; s < d->num_rigid_shapes; s++) {
            std::cout << id << ",3," << s;
            r3(d->aabb_min[s]);
            r3(d->aabb_max[s]);
            std::cout << '\n';
        }
        std::cout << id << ",4," << d->bins_per_axis.x << ',' << d->bins_per_axis.y << ',' << d->bins_per_axis.z;
        r3(d->bin_size);
        r3(d->global_origin);
        r3(d->max_bounding_point);
        std::cout << ',' << d->pair_shapeIDs.size();
        for (auto p : d->pair_shapeIDs)
            std::cout << ',' << (int)(p >> 32) << ',' << (int)(p & 0xffffffff);
        std::cout << '\n' << id << ",5";
        for (auto a : *d->state_data.active_rigid)
            std::cout << ',' << (int)a;
        std::cout << '\n';
        for (uint c = 0; c < d->num_rigid_contacts; c++) {
            long long s = d->contact_shapeIDs[c];
            std::cout << id << ",6," << d->bids_rigid_rigid[c].x << ',' << d->bids_rigid_rigid[c].y << ','
                      << (int)(s >> 32) << ',' << (int)(s & 0xffffffff);
            r3(d->norm_rigid_rigid[c]);
            r3(d->cpta_rigid_rigid[c]);
            r3(d->cptb_rigid_rigid[c]);
            std::cout << ',' << d->dpth_rigid_rigid[c] << ',' << d->erad_rigid_rigid[c] << '\n';
        }
    }
    void ray(const ChVector3d& from, const ChVector3d& to) {
        ChRayTest tester(probe->data());
        ChRayTest::RayHitInfo info;
        bool hit = probe->data()->num_active_bins != 0 && tester.Check(real3(from.x(), from.y(), from.z()),
                                                                     real3(to.x(), to.y(), to.z()), info);
        std::cout << id << ",7";
        v3(from);
        v3(to);
        std::cout << ',' << hit;
        if (hit) {
            std::cout << ',' << info.shapeID << ',' << probe->data()->shape_data.id_rigid[info.shapeID];
            r3(info.point);
            r3(info.normal);
            std::cout << ',' << info.t << ',' << info.dist;
        }
        std::cout << '\n';
    }
};

// The cluster: 12 bodies on a 3 x 2 x 2 lattice (spacing 0.32), 30 shapes.
static void cluster(Scene& s, bool fixed_some, bool families) {
    seed = 0x2545F4914F6CDD1Dull;
    const int types[] = {0, 1, 2, 3, 4, 5, 6, 7, 12, 14};
    int k = 0;
    for (int b = 0; b < 12; b++) {
        ChVector3d p(0.32 * (b % 3) + range(-0.04, 0.04), 0.32 * ((b / 3) % 2) + range(-0.04, 0.04),
                     0.32 * (b / 6) + range(-0.04, 0.04));
        auto body = s.body(p, quat(), fixed_some && b % 4 == 1);
        if (families && b % 5 == 2) {
            body->GetCollisionModel()->SetFamily(2);
            body->GetCollisionModel()->DisallowCollisionsWith(3);
        }
        if (families && b % 5 == 4)
            body->GetCollisionModel()->SetFamily(3);
        int n = b < 6 ? 3 : 2;
        for (int j = 0; j < n; j++) {
            ChVector3d lp(range(-0.08, 0.08), range(-0.08, 0.08), range(-0.08, 0.08));
            s.shape(b, body, types[k++ % 10], lp, quat());
        }
    }
}

int main() {
    std::cout << std::setprecision(17);
    const ChVector3d o(0, 0, 0);
    const double rays[40][6] = {
        {-1, 0.1, 0.1, 1.5, 0.3, 0.4},    {-1, 0.3, 0.2, 1.5, 0.3, 0.2},    {0.3, -1, 0.1, 0.3, 1.5, 0.2},
        {0.6, -1, 0.3, 0.6, 1.5, 0.3},    {0.1, 0.1, -1, 0.1, 0.1, 1.5},    {0.64, 0.32, -1, 0.64, 0.32, 1.5},
        {0.32, 0.32, 1.5, 0.32, 0.32, -1}, {1.5, 0.0, 0.0, -1, 0.0, 0.0},   {1.5, 0.32, 0.32, -1, 0.32, 0.32},
        {-1, -1, -1, 1.5, 1.5, 1.5},      {1.5, 1.5, 1.5, -1, -1, -1},      {-1, 1.5, -1, 1.5, -1, 1.5},
        {0.0, 0.0, 0.0, 0.64, 0.32, 0.32}, {0.32, 0, 0, 0.32, 0, 0.32},     {0.16, 0.16, 0.16, 0.3, 0.3, 0.3},
        {-1, 0.16, 0.16, -0.5, 0.16, 0.16}, {-1, 0.2, 0.25, 0.2, 0.2, 0.25}, {2, 2, 2, 3, 3, 3},
        {0.5, -0.5, 0.3, 0.5, 1.0, 0.3},  {0.2, 0.6, -0.5, 0.3, 0.1, 1.0},  {-0.5, -0.2, 0.1, 1.2, 0.5, 0.4},
        {1.2, 0.5, 0.45, -0.5, 0.0, 0.05}, {0.05, 0.45, 1.0, 0.6, -0.2, -0.4}, {0.9, 0.9, 0.9, 0.1, 0.0, -0.1},
        {0.32, 0.0, -1.0, 0.33, 0.01, 1.0}, {0.0, 0.32, -1.0, 0.01, 0.31, 1.0}, {0.64, 0.0, 1.0, 0.63, 0.01, -1.0},
        {-0.3, -0.3, 0.32, 1.0, 1.0, 0.32}, {1.0, -0.3, 0.16, -0.3, 1.0, 0.16}, {-0.3, 0.16, 0.48, 1.0, 0.16, 0.48},
        {0.48, -0.3, 0.0, 0.48, 1.0, 0.0}, {0.16, -0.3, 0.32, 0.16, 1.0, 0.32}, {0.8, 0.32, -0.3, 0.8, 0.32, 0.6},
        {-0.2, 0.05, -0.2, 0.9, 0.4, 0.6}, {0.7, 0.45, -0.4, 0.0, 0.0, 0.7}, {0.25, -0.4, 0.55, 0.45, 0.8, -0.2},
        {0.33, 0.31, 0.15, 0.33, 0.31, 0.17}, {0.3, 0.3, 0.3, 0.3, 0.3, 0.3001}, {-0.1, 0.32, 0.32, 0.8, 0.32, 0.32},
        {0.96, 0.0, 0.32, -0.3, 0.0, 0.32}};
    {
        Scene s(0);
        cluster(s, false, false);
        s.run(2, 0.02, 0, ChVector3d(4, 3, 3), false, o, o);
        for (auto& r : rays)
            s.ray(ChVector3d(r[0], r[1], r[2]), ChVector3d(r[3], r[4], r[5]));
    }
    for (int a = 0; a < 2; a++) {
        Scene s(1 + a);
        cluster(s, false, false);
        s.run(a, 0.02, 0, ChVector3d(4, 3, 3), false, o, o);
    }
    {
        Scene s(3);
        cluster(s, true, true);
        s.run(2, 0.05, 2, ChVector3d(2, 0, 0), true, ChVector3d(-0.2, -0.2, -0.2), ChVector3d(0.45, 0.45, 0.2));
    }
    {
        Scene s(4);
        seed = 0x9E3779B97F4A7C15ull;
        auto ground = s.body(ChVector3d(0, 0, -0.1), ChQuaterniond(1, 0, 0, 0), true);
        std::vector<ChVector3d> floor = {{-1, -1, 0}, {1, -1, 0}, {1, 1, 0}, {-1, -1, 0}, {1, 1, 0}, {-1, 1, 0}};
        s.mesh(0, ground, floor, ChVector3d(0, 0, 0.1), ChQuaterniond(1, 0, 0, 0));
        auto lower = s.body(ChVector3d(0, 0, 0.199), ChQuaterniond(1, 0, 0, 0));
        lower->AddCollisionShape(chrono_types::make_shared<ChCollisionShapeBox>(s.mat, 0.4, 0.4, 0.4));
        s.head(1, lower, 2, o, ChQuaterniond(1, 0, 0, 0), 3);
        v3(ChVector3d(0.2, 0.2, 0.2));
        std::cout << '\n';
        auto upper = s.body(ChVector3d(0.01, -0.02, 0.597), QuatFromAngleZ(CH_PI / 4));
        upper->AddCollisionShape(chrono_types::make_shared<ChCollisionShapeBox>(s.mat, 0.4, 0.4, 0.4));
        s.head(2, upper, 2, o, ChQuaterniond(1, 0, 0, 0), 3);
        v3(ChVector3d(0.2, 0.2, 0.2));
        std::cout << '\n';
        auto cap = s.body(ChVector3d(0.6, 0.2, 0.33), QuatFromAngleX(0.3));
        cap->AddCollisionShape(chrono_types::make_shared<ChCollisionShapeCapsule>(s.mat, 0.1, 0.5));
        s.head(3, cap, 6, o, ChQuaterniond(1, 0, 0, 0), 2);
        std::cout << ",0.10000000000000001,0.5\n";
        auto ball = s.body(ChVector3d(-0.5, 0.4, 0.09), ChQuaterniond(1, 0, 0, 0));
        ball->AddCollisionShape(chrono_types::make_shared<ChCollisionShapeSphere>(s.mat, 0.1));
        s.head(4, ball, 0, o, ChQuaterniond(1, 0, 0, 0), 1);
        std::cout << ",0.10000000000000001\n";
        auto top = s.body(ChVector3d(0.05, 0.03, 0.895), ChQuaterniond(1, 0, 0, 0));
        top->AddCollisionShape(chrono_types::make_shared<ChCollisionShapeSphere>(s.mat, 0.1));
        s.head(5, top, 0, o, ChQuaterniond(1, 0, 0, 0), 1);
        std::cout << ",0.10000000000000001\n";
        auto cyl = s.body(ChVector3d(0.6, -0.5, 0.3), ChQuaterniond(1, 0, 0, 0));
        cyl->AddCollisionShape(chrono_types::make_shared<ChCollisionShapeCylinder>(s.mat, 0.1, 0.4));
        s.head(6, cyl, 4, o, ChQuaterniond(1, 0, 0, 0), 2);
        std::cout << ",0.10000000000000001,0.40000000000000002\n";
        s.run(2, 0.01, 0, ChVector3d(3, 3, 2), false, o, o);
        for (int i = 0; i < 8; i++)
            s.ray(ChVector3d(-0.9 + 0.25 * i, 0.4 - 0.1 * i, 1.5), ChVector3d(-0.9 + 0.25 * i, 0.4 - 0.1 * i, -0.5));
        // Cylinder caps and side (C++ takes the axis on Y), starts inside a
        // ball and a box, and a ray ending short of the floor.
        s.ray(ChVector3d(0.6, 0.2, 0.3), ChVector3d(0.6, -1, 0.3));
        s.ray(ChVector3d(0.62, -1.0, 0.31), ChVector3d(0.62, 0.0, 0.31));
        s.ray(ChVector3d(0.6, -0.5, 1.0), ChVector3d(0.6, -0.5, 0.0));
        s.ray(ChVector3d(-0.5, 0.4, 0.1), ChVector3d(-0.5, 0.4, 1.0));
        s.ray(ChVector3d(0.05, 0.05, 0.2), ChVector3d(1.0, 0.05, 0.2));
        s.ray(ChVector3d(-0.8, -0.8, 1.0), ChVector3d(-0.8, -0.8, 0.05));
    }
    {
        Scene s(5);
        cluster(s, false, false);
        s.run(2, 0.02, 1, ChVector3d(0.25, 0.25, 0.25), false, o, o);
    }
    {
        Scene s(6);
        seed = 0xD1B54A32D192ED03ull;
        for (int b = 0; b < 4; b++) {
            auto body = s.body(ChVector3d(0.25 * b, 0.05 * b, 0.1 * (b % 2)), quat());
            s.shape(b, body, b % 2 ? 7 : 6, ChVector3d(0.1, -0.05, 0.08), quat());
        }
        s.run(2, 0.03, 0, ChVector3d(2, 2, 2), false, o, o);
    }
    return 0;
}
CPP
"$compiler" -std=c++17 -O2 -DNDEBUG -ffp-contract=off -DTHRUST_DEVICE_SYSTEM=THRUST_DEVICE_SYSTEM_CPP \
    -DTHRUST_HOST_SYSTEM=THRUST_HOST_SYSTEM_CPP -I"$root/src" -I"$build" -isystem "$eigen" \
    "$tmp/reference.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
OMP_NUM_THREADS=1 "$tmp/reference" >"$out/collision-system.csv"
