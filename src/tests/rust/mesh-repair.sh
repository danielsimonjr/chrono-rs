#!/usr/bin/env bash
# bash mesh-repair.sh BUILD OUT
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/mesh-repair.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/geometry/ChTriangleMeshConnected.h"
#include <array>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <map>
#include <stdexcept>
#include <vector>

using namespace chrono;
using Mesh = ChTriangleMeshConnected;
void emit(double value) {
    if (!std::isfinite(value)) throw std::runtime_error("Nonfinite field");
    std::cout << ',' << value;
}
template <typename V>
void xyz(const V& v) { emit(v.x()); emit(v.y()); emit(v.z()); }

void geometry(const Mesh& mesh) {
    for (const auto& p : mesh.GetCoordsVertices()) xyz(p);
    for (const auto& f : mesh.GetIndicesVertices()) xyz(f);
}

// Input is a soup. Export the actual C++ weld before applying the known
// removals and winding changes, then query Chrono's corrected surface.
using V=ChVector3d;
void test(int id, Mesh m, double tolerance, std::vector<int> keep, unsigned flip, bool closed=false) {
    auto& faces=m.GetIndicesVertices();
    auto& uv=m.GetIndicesUV();
    uv=faces;
    for (size_t i=0;i<m.GetNumVertices();++i)
        m.GetCoordsUV().emplace_back(i,-double(i));
    for (size_t i=0;i<faces.size();++i)
        m.GetIndicesMaterials().push_back(10+i);
    std::cout << id;
    emit(tolerance); emit(faces.size()); emit(keep.size()); emit(flip); emit(closed);
    for (auto p:m.GetCoordsVertices()) xyz(p);
    emit(m.RepairDuplicateVertices(tolerance));
    geometry(m);
    Mesh result;
    result.GetCoordsVertices()=m.GetCoordsVertices();
    for(int i:keep){
        if (uv[i]!=ChVector3i(3*i,3*i+1,3*i+2) || m.GetIndicesMaterials()[i]!=10+i)
            throw std::runtime_error("Unexpected channel change");
        auto f=faces[i], tex=uv[i];
        if(flip & (1u<<i)){
            std::swap(f.y(),f.z());
            std::swap(tex.y(),tex.z());
        }
        result.GetIndicesVertices().push_back(f);
        emit(i); xyz(f); xyz(tex); emit(m.GetIndicesMaterials()[i]);
    }
    std::vector<std::array<int,4>> neighbors;
    if(!result.ComputeNeighbouringTriangleMap(neighbors)) throw std::runtime_error("Invalid reference map");
    for(auto n:neighbors) {emit(n[1]);emit(n[2]);emit(n[3]);}
    if(closed) {
        double mass;
        V center;
        ChMatrix33d inertia;
        result.ComputeMassProperties(true,mass,center,inertia);
        emit(mass);
    }
    std::cout << '\n';
}

void tetra(Mesh& m, V base, unsigned flip) {
    V a=base,b=base+VECT_X,c=base+VECT_Y,d=base+VECT_Z;
    auto add=[&](int i,V p,V q,V r){
        if(flip & (1u<<i)) std::swap(q,r);
        m.AddTriangle(p,q,r);
    };
    add(0,a,c,b); add(1,a,b,d); add(2,a,d,c); add(3,b,c,d);
}

int main() {
    std::cout << std::setprecision(17);
    Mesh panel;
    panel.AddTriangle(VNULL,VECT_X,VECT_Y);
    panel.AddTriangle(VECT_X,VECT_X+VECT_Y,VECT_Y);
    test(0,panel,.125,{0,1},0);
    Mesh bent;
    bent.AddTriangle(VNULL,VECT_X,VECT_Y);
    bent.AddTriangle({1.0625,0,0},VECT_Y,{1,1,1});
    test(1,bent,.125,{0,1},2);
    Mesh inward;
    tetra(inward,VNULL,15);
    test(2,inward,.125,{0,1,2,3},15,true);
    Mesh pair;
    tetra(pair,VNULL,5);
    tetra(pair,V(3,1,-4),14);
    test(3,pair,.125,{0,1,2,3,4,5,6,7},229,true);
    Mesh dirty(panel);
    dirty.AddTriangle(VECT_X,{1.0625,0,0},VECT_Y); // repeated vertex IDs after welding
    dirty.AddTriangle(VECT_Y,VNULL,VECT_X);        // duplicate of face 0
    dirty.AddTriangle(VNULL,{.5,0,0},{1,.0625,0}); // distinct collinear points after welding
    dirty.AddTriangle(VECT_X,VNULL,VECT_Z);
    test(4,dirty,.125,{0,1,5},0);
    Mesh first;
    first.AddTriangle({-.09375,0,0},VECT_Y,VECT_Z);
    first.AddTriangle({.0625,0,0},{2,1,0},{2,0,1});
    first.AddTriangle({0,0,0},{3,1,0},{3,0,1});
    test(5,first,.125,{0,1,2},0);
    test(6,panel,0,{0,1},0);
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$build" -isystem "$eigen" \
    "$tmp/reference.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" >"$out/mesh-repair.csv"
