#!/usr/bin/env bash
# bash bullet-queries.sh BUILD OUT
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/bullet-queries.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
# Rows use a segment c+t*d with half length h. The point p is projected
# onto its supporting line. The plane passes through p with normal n,
# and the cylinder has center p, axis n, half length 1 and radius .5.
# The box has half dimensions (1,2,3). Every query uses the same local axes.
cat >"$tmp/reference.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include "chrono/collision/bullet/ChCollisionUtilsBullet.h"
using namespace chrono;
using namespace chrono::bt_utils;
using V = cbtVector3;

void xyz(V v) {
    std::cout << v.x() << ',' << v.y() << ',' << v.z() << ',';
}
void query(V c, V d, float h, V p, V n, float tol = 1e-5f) {
    V box(1,2,3);
    xyz(c); xyz(d);
    std::cout << h << ',';
    xyz(p); xyz(n);
    std::cout << tol << ',';
    xyz(ProjectPointOnLine(c,d,p));
    std::cout << DistancePointToLine(c,d,p) << ',';
    V q = c;
    int mask = SnapPointToBox(box,q);
    xyz(q);
    std::cout << mask << ',' << PointInsideBox(box,c) << ',' << FindClosestBoxFace(box,c) << ',';
    cbtScalar t,lo,hi;
    bool hit = IntersectLinePlane(c,d,p,n,tol,t);
    std::cout << hit << ',' << (hit?t:0) << ',';
    hit = IntersectSegmentBox(box,c,d,h,tol,lo,hi);
    std::cout << hit << ',' << (hit?lo:0) << ',' << (hit?hi:0) << ',';
    hit = IntersectSegmentCylinder(c,d,h,p,n,1,.5,tol,lo,hi);
    std::cout << hit << ',' << (hit?lo:0) << ',' << (hit?hi:0) << '\n';
}

int main(){
    std::cout << std::setprecision(17);
    V zero(0,0,0),x(1,0,0),y(0,1,0),z(0,0,1);
    // Center, inclusive boundaries, face ties, signed faces and all eight snap masks.
    for(int mask=0;mask<8;++mask){
        for(float sign:{-1.f,1.f}){
            V c=sign*V(mask&1?1.5:0,mask&2?2.5:0,mask&4?3.5:0);
            query(c,V(2,3,4).normalized(),8,zero,z);
        }
    }
    for(auto c:{V(1,2,3),V(-1,-2,-3),V(-.125,2,0),V(0,-2,0),V(0,0,3),V(0,0,-3)})
        query(c,x,2,zero,z);
    // Slab and end-cap checks from utest_COLL_bullet_utils.cpp.
    for(auto c:{V(.25,3.25,1),V(1.25,1.5,1),V(.25,1.5,1),V(.25,-1.5,1),V(.25,.25,1),
                V(.25,1.75,.25),V(.25,1.25,.25),V(.25,-1.25,.25),V(.25,.25,.25)}){
        for(float h:{.5f,3.f}) query(c,y,h,zero,y);
    }
    // Tangency, cap plane, endpoint hit, short segment, parallel threshold.
    for(auto c:{V(0,.5,0),V(0,.50001,0),V(0,.49999,0),V(0,0,1),V(0,0,1.01),V(1,0,0),V(1.5,0,0)})
        query(c,x,.5,zero,z);
    query(z,x,0,zero,z);
    for(float tilt:{-1e-4f,1e-7f,1e-5f,1e-4f}) {
        query(V(1.00001,0,0),V(tilt,1,0).normalized(),2,zero,x);
        query(V(.25,0,0),V(tilt,1,0).normalized(),2,zero,y);
    }
    for(auto n:{V(.25,1,-.75).normalized(), V(-2,-1,3).normalized()}){
        for(auto d:{n,-n,V(.5,.25,1).normalized(),n.cross(y).normalized()}){
            auto p=cbtVector3CH(ChVector3d(.3,-.7,.12));
            query(p+V(.1,.2,.1),d,5,p,n);
            query(p+V(-.2,.4,.2),d,.5,p,n);
        }
    }
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" \
    "$tmp/reference.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" >"$out/bullet-queries.csv"
