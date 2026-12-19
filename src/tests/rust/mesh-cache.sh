#!/usr/bin/env bash
# Build against the same single-precision shared Chrono_core as mesh-refresh.sh.
#   bash src/tests/rust/mesh-cache.sh /path/to/build /path/to/output
#
# cache.csv records each cache operation and the resulting slots in Bullet order.
# 0 starts an empty cache, 1 offers a new point then refreshes, 2 only refreshes.
# A and B use position and wxyz orientation. Each point occupies ten columns:
# local A, local B, world normal on B, signed distance. The candidate fields
# are placeholders for operations 0 and 2. Exactly count slot groups follow.
set -euo pipefail
build=$(realpath "${1:?Provide a configured Chrono_core build directory}")
mkdir -p "${2:?Provide a scratch output directory}"
out=$(realpath "$2")
cache=$build/CMakeCache.txt
if [[ ! -r "$build/lib/libChrono_core.so" || ! -r "$cache" ]]; then
    echo "Expected a shared Chrono_core build with CMakeCache.txt under $build" >&2
    exit 1
fi
setting() { sed -n "s/^$1:[^=]*=//p" "$cache"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
if [[ ! -r "$eigen/Eigen/Core" ]]; then
    for inc in /usr/include/eigen3 /usr/local/include/eigen3; do
        if [[ -r "$inc/Eigen/Core" ]]; then eigen=$inc; break; fi
    done
fi
if [[ ! -r "$eigen/Eigen/Core" ]]; then
    echo "Set EIGEN3_INCLUDE_DIR to the Eigen include directory used by Chrono_core" >&2
    exit 1
fi
cat > "$out/cache.cpp" <<'CPP'
#include "BulletCollision/CollisionDispatch/cbtCollisionObject.h"
#include "BulletCollision/CollisionDispatch/cbtCollisionObjectWrapper.h"
#include "BulletCollision/CollisionDispatch/cbtManifoldResult.h"
#include "BulletCollision/NarrowPhaseCollision/cbtPersistentManifold.h"
#include "chrono/core/ChMatrix33.h"
#include "chrono/core/ChRotation.h"
#include <cmath>
#include <iomanip>
#include <iostream>

using namespace chrono;
using V = cbtVector3;
static_assert(sizeof(cbtScalar) == 4, "This fixture needs scalar single-precision Bullet");

struct Pose {
    V origin{0, 0, 0};
    ChQuaterniond q{1, 0, 0, 0};

    cbtTransform transform() const {
        // ChCollisionModelBullet::SyncPosition casts entries of ChMatrix33d.
        ChMatrix33d r(q);
        return cbtTransform(cbtMatrix3x3(r(0,0), r(0,1), r(0,2),
                                         r(1,0), r(1,1), r(1,2),
                                         r(2,0), r(2,1), r(2,2)), origin);
    }
};

void xyz(V v) {
    std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
}

void pose(const Pose& p) {
    xyz(p.origin);
    std::cout << ',' << p.q.e0() << ',' << p.q.e1() << ',' << p.q.e2() << ',' << p.q.e3();
}

void point(V localA, V localB, V normal, float distance) {
    xyz(localA);
    xyz(localB);
    xyz(normal);
    std::cout << ',' << distance;
}

struct Trial {
    int id, frame = 0;
    cbtCollisionObject a, b;
    cbtPersistentManifold cache;
    Pose pa, pb;

    Trial(int id, float threshold) : id(id), cache(&a, &b, 0, threshold, BT_LARGE_FLOAT) {
        step(0);
    }

    void hit(float x, float y, float distance, V n = V(0, 0, 1)) {
        // Prescribe A's world witness on the same plane for the merge tests.
        step(1, V(x, y, 0) - n * distance, n, distance);
    }

    void miss() { step(2); }

    void step(int op, V worldB = V(0, 0, 0), V normal = V(0, 0, 1), float distance = 0) {
        a.setWorldTransform(pa.transform());
        b.setWorldTransform(pb.transform());
        const auto& ta = a.getWorldTransform();
        const auto& tb = b.getWorldTransform();
        std::cout << id << ',' << frame++ << ',' << op << ',' << cache.getContactBreakingThreshold();
        pose(pa);
        pose(pb);
        if (op == 1) {
            // Capture the input before refresh so the depth used for pruning
            // need not equal the depth later reconstructed from local points.
            point(ta.invXform(worldB + normal * distance), tb.invXform(worldB), normal, distance);
            cbtCollisionObjectWrapper wa(nullptr, nullptr, &a, ta, -1, -1);
            cbtCollisionObjectWrapper wb(nullptr, nullptr, &b, tb, -1, -1);
            cbtManifoldResult result(&wa, &wb);
            result.setShapeIdentifiersA(-1, -1);
            result.setShapeIdentifiersB(-1, -1);
            result.setPersistentManifold(&cache);
            result.addContactPoint(normal, worldB, distance);
        } else {
            point(V(0, 0, 0), V(0, 0, 0), normal, 0);
        }
        if (op != 0)
            cache.refreshContactPoints(ta, tb);
        std::cout << ',' << cache.getNumContacts();
        for (int i = 0; i < cache.getNumContacts(); ++i) {
            const auto& p = cache.getContactPoint(i);
            point(p.m_localPointA, p.m_localPointB, p.m_normalWorldOnB, p.getDistance());
        }
        std::cout << '\n';
    }
};

int main() {
    std::cout << std::setprecision(17)
        << "case,frame,op,threshold,ax,ay,az,aw,aqx,aqy,aqz,bx,by,bz,bw,bqx,bqy,bqz,"
           "lax,lay,laz,lbx,lby,lbz,nx,ny,nz,distance,count,repeatedPerSlot(localA localB normal distance)\n";
    {
        // Strict merge radius, equidistant neighbors, changing B and normal,
        // rejected candidate, inclusive normal and transverse refresh limits.
        Trial t(1, .125f);
        t.hit(0, 0, -.25f);
        t.hit(.125f, 0, -.25f);
        t.hit(.0625f, 0, -.25f);
        t.hit(.1171875f, 0, -.5f, V(0, 1, 0));
        t.hit(.5f, 0, .25f);
        t.hit(.75f, 0, .125f);
        t.pb.origin.setX(.125f);
        t.miss();
        t.pb.origin.setX(.126f);
        t.miss();
    }
    {
        // The old deepest point competes with a new point *before* refresh.
        // A moves far enough that refreshing first would change that winner.
        Trial t(2, .03125f);
        t.hit(0, 0, -.046875f);
        t.hit(1, 1, -.015625f);
        t.hit(0, 1, -.015625f);
        t.hit(1, 0, -.015625f);
        t.pa.origin.setZ(.03125f);
        t.hit(.0625f, .0625f, -.03125f);
        t.hit(.5f, .5f, -.25f);
        t.hit(.625f, .75f, -.125f);
        t.miss();
    }
    {
        // All four area scores tie on a line, including the deepest slot.
        Trial t(3, .01f);
        for (int i = 0; i < 6; ++i)
            t.hit(i * .25f, 0, i == 0 ? -.25f : -.015625f);
    }
    {
        // Selective normal deletion swaps the last point into slot zero.
        // Rotation then moves the outer points outside the transverse limit.
        Trial t(4, .03125f);
        t.hit(.125f, 0, 0);
        t.hit(.5f, 0, -.125f);
        t.hit(1, 0, -.125f);
        t.hit(0, 0, -.125f);
        t.pa.origin.setZ(.0625f);
        t.miss();
        t.pb.q = QuatFromAngleZ(.05);
        t.miss();
        t.pb.q = QuatFromAngleZ(.125);
        t.miss();
        t.pa.origin.setZ(.25f);
        t.miss();
    }
    {
        // Zero threshold accepts coincident points but never merges them.
        Trial t(5, 0);
        for (int i = 0; i < 5; ++i)
            t.hit(0, 0, -.015625f);
        t.miss();
        t.pb.origin.setX(1e-8f);
        t.miss();
        t.hit(0, 0, 1e-8f);
        t.hit(0, 0, 0);
        t.miss();
    }
    {
        Trial t(6, 0);
        t.pa = {V(.375f, .5f, -.125f), QuatFromAngleZ(.37)};
        t.pb = {V(-.25f, .25f, .5f), QuatFromAngleX(.21)};
        for (int i = 0; i < 12; ++i)
            t.hit(i / 16.f, .25f, -.0625f);
    }
    // Moving poses, changing world normals, intermittent gaps and long runs
    // of area-based pruning under four positive breaking thresholds.
    for (int k = 0; k < 4; ++k) {
        Trial t(7 + k, .00390625f * (1 << k));
        for (int i = 0; i < 128; ++i) {
            double a = .001 * (i + 13 * k);
            t.pa = {V(.2f, .5f, .1f), QuatFromAngleX(a) * QuatFromAngleZ(.23)};
            t.pb = {V(.3f, .5f, .2f), QuatFromAngleY(-.8 * a) * QuatFromAngleX(.19)};
            if (i % 11 == 0) {
                t.miss();
            } else {
                V normal(std::sin(a), .25f, std::cos(a));
                t.hit((i * 7 % 17) / 16.f, (i * 13 % 19) / 16.f, -(1 + i % 5) / 128.f, normal.normalized());
            }
        }
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -I"$root/src/chrono/collision/bullet" -isystem "$eigen" \
    "$out/cache.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/cache"
"$out/cache" > "$out/cache.csv"
