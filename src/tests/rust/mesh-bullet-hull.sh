#!/usr/bin/env bash
# bash mesh-bullet-hull.sh BUILD OUT
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/mesh-bullet-hull.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
# Point, line, flat panel, nearly coincident and near-extreme vertices.
cat >"$tmp/solids.chulls" <<'POINTS'
hull
0 0 0
hull
0 0 0
2 0 0
hull
0 0 0
2 0 0
2 3 0
0 3 0
hull
0 0 0
1 0 0
0 1 0
0 0 1
1.0002 0 0
0.5 0.5 0.0001
hull
0 0 0
1 1 1
1 1 1
0 0 0
POINTS
# dataset, hull, point count, source XYZ, output counts, vertices,
# triangles, mass, center of mass, row-major centroidal inertia.
cat >"$tmp/reference.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include "chrono/collision/ChCollisionShapeConvexHull.h"
#include "chrono/physics/ChBodyEasy.h"
#include "chrono/physics/ChContactMaterialNSC.h"
#include "chrono/geometry/ChTriangleMeshConnected.h"
using namespace chrono;
template<class T> void xyz(T v) {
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
            ChBodyEasyConvexHullAuxRef body(points,2.,false,false);
            const auto mesh=body.GetMesh();
            if (!mesh) throw std::runtime_error("Hull failure");
            std::cout << id << ',' << k++ << ',' << points.size();
            for(auto p:points) xyz(p);
            std::cout << ',' << mesh->GetCoordsVertices().size() << ',' << mesh->GetIndicesVertices().size();
            for(auto p:mesh->GetCoordsVertices()) xyz(p);
            for(auto f:mesh->GetIndicesVertices()) xyz(f);
            ChBodyEasyConvexHull centered(points,2.,false,false);
            std::cout << ',' << centered.GetMass();
            xyz(body.GetFrameCOMToRef().GetPos());
            const auto& I=centered.GetInertia();
            for(int r=0;r<3;++r) for(int c=0;c<3;++c) std::cout << ',' << I(r,c);
            std::cout << '\n';
        }
    }
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" \
    "$tmp/reference.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$tmp/solids.chulls" "$root/data/vehicle/M113/shoe_collision.chulls" \
    "$root/data/models/tractor_wheel/tractor_wheel_knobs.chulls" \
    "$root/data/models/tractor_wheel/tractor_wheel_slice.chulls" >"$out/mesh-bullet-hull.csv"
