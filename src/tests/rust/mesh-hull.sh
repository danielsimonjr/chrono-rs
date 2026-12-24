#!/usr/bin/env bash
# bash mesh-hull.sh BUILD OUT
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/mesh-hull.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
# Each row: dataset, hull, point count, XYZ input, bounds, support IDs.
# Dataset 0 additionally reports body mass, original center, and row-major
# centroidal inertia for ChBodyEasyConvexHull at density 2.
cat >"$tmp/solids.chulls" <<'POINTS'
# translated tetrahedron, repeated corner and interior points
hull
1 2 3
3 2 3
1 4 3
1 2 7
1.5 2.5 3.5
1 2 3
hull
-1 -2 -4
1 -2 -4
-1 2 -4
1 2 -4
-1 -2 4
1 -2 4
-1 2 4
1 2 4
0 0 0
0 0 -4
hull
1 0 0
-1 0 0
0 1 0
0 -1 0
0 0 2
0 0 -2
0 0 0
hull
0 0 0
4 0 0
4 2 0
0 2 0
1 0 4
5 0 4
5 2 4
1 2 4
2 1 0
2.25 1 1
hull
0 0 0
1 2 0
3 0 0
0 0 2
1 2 2
3 0 2
POINTS
cat >"$tmp/reference.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include "chrono/collision/ChCollisionShapeConvexHull.h"
#include "chrono/physics/ChBodyEasy.h"
#include "chrono/physics/ChContactMaterialNSC.h"
using namespace chrono;
void xyz(ChVector3d v) {
    std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
}
int main(int argc,char** argv) {
    std::cout << std::setprecision(17);
    auto material=chrono_types::make_shared<ChContactMaterialNSC>();
    for(int id=0;id<argc-1;++id) {
        auto hulls=ChCollisionShapeConvexHull::Read(material,argv[id+1]);
        int k=0;
        for(auto& hull:hulls) {
            const auto& points=hull->GetPoints();
            auto bounds=hull->GetBoundingBox();
            std::cout << id << ',' << k++ << ',' << points.size();
            for(auto p:points) xyz(p);
            xyz(bounds.min); xyz(bounds.max);
            for (auto dir:{VECT_X,-VECT_Y,VECT_Z,ChVector3d(2,-3,5)}) {
                size_t first=0;
                for(size_t i=1;i<points.size();++i)
                    if(points[i].Dot(dir)>points[first].Dot(dir)) first=i;
                std::cout << ',' << first;
            }
            if(id==0){
                ChBodyEasyConvexHull body(points,2.,false,false);
                ChBodyEasyConvexHullAuxRef original(points,2.,false,false);
                if(!body.GetMesh() || !original.GetMesh()) throw std::runtime_error("Hull failure");
                std::cout << ',' << body.GetMass();
                xyz(original.GetFrameCOMToRef().GetPos());
                const auto& I=body.GetInertia();
                for(int r=0;r<3;++r) for(int c=0;c<3;++c) std::cout << ',' << I(r,c);
            }
            std::cout << '\n';
        }
    }
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" \
    "$tmp/reference.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$tmp/solids.chulls" "$root/data/vehicle/M113/shoe_collision.chulls" \
    "$root/data/models/tractor_wheel/tractor_wheel_knobs.chulls" \
    "$root/data/models/tractor_wheel/tractor_wheel_slice.chulls" >"$out/mesh-hull.csv"
