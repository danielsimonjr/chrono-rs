#!/usr/bin/env bash
# bash mesh-edit.sh BUILD OUT
# id, face, local edge, translation, matrix (row-major), merged bounds
# (min/max), directed then canonical endpoints, four split child IDs,
# appended scalar/int/flag/vector, vertex count, triangle count, xyz, faces,
# neighbor rows, then length-prefixed Wavefront and binary STL bytes.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/mesh-edit.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/geometry/ChTriangleMeshConnected.h"
#include <algorithm>
#include <array>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <iterator>
#include <stdexcept>
#include <vector>

using namespace chrono;
using Mesh = ChTriangleMeshConnected;
using Adjacency = std::vector<std::array<int,4>>;
template <typename V>
void xyz(const V& v) { std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z(); }

// A program that writes a text file on Windows ends each line with CR LF. Count the file as it is written on Linux.
void dump(const std::string& file, bool text) {
    std::ifstream input(file, std::ios::binary);
    std::string bytes((std::istreambuf_iterator<char>(input)), {});
    if (text) bytes.erase(std::remove(bytes.begin(), bytes.end(), '\r'), bytes.end());
    if (bytes.empty()) throw std::runtime_error("Missing geometry output");
    std::cout << ',' << bytes.size();
    for (unsigned char byte : bytes) std::cout << ',' << int(byte);
}

void run(int id, const std::string& dir) {
    Mesh a;
    a.GetCoordsVertices() = {{0,0,0},{1,0,0},{0,1,0},{1,1,0}};
    a.GetIndicesVertices() = {{0,1,2},{1,3,2}};
    const int face = id / 3;
    const int edge = id % 3;
    ChVector3d d(1.25,-2,.5);
    ChMatrix33d m;
    m << (id%2 ? -1. : 1.),.5,0,
          0,1.5,.25,
          .25,-.5,1;
    a.Transform(d,m);
    Mesh b;
    b.AddTriangle({-.5,1,0}, {-.25,1,1}, {-.5,1.5,1});
    std::vector<Mesh> meshes{a,b};
    auto merged = Mesh::Merge(meshes);
    auto box = merged.GetBoundingBox();
    std::cout << id << ',' << face << ',' << edge;
    xyz(d);
    for (int i=0;i<3;++i) for (int j=0;j<3;++j) std::cout << ',' << m(i,j);
    xyz(box.min); xyz(box.max);
    auto f=merged.GetIndicesVertices().at(face);
    for (bool canonical : {false,true}) {
        auto [u,v]=merged.GetTriangleEdgeIndices(f,edge,canonical);
        std::cout << ',' << u << ',' << v;
    }
    Adjacency neighbors;
    if (!merged.ComputeNeighbouringTriangleMap(neighbors)) throw std::runtime_error("Nonmanifold");
    const int other=neighbors.at(face)[1+edge];
    int across=-1;
    if (other>=0) {
        for (int i=0; i<3; ++i)
            if (neighbors[other][1+i] == face) across=i;
        if (across<0) throw std::runtime_error("Invalid neighbor");
    }
    std::vector<double> scalars;
    std::vector<int> markers;
    std::vector<bool> flags;
    for (int i=0;i<int(merged.GetNumVertices());++i) {
        scalars.push_back(.25*i*i);
        markers.push_back(2-i);
        flags.push_back(i%3==1);
    }
    auto vectors=merged.GetCoordsVertices();
    std::vector<std::vector<double>*> sd{&scalars};
    std::vector<std::vector<int>*> si{&markers};
    std::vector<std::vector<bool>*> sb{&flags};
    std::vector<std::vector<ChVector3d>*> sv{&vectors};
    int a1,a2,b1,b2;
    if (!merged.SplitEdge(face,other,edge,across,a1,a2,b1,b2,neighbors,sd,si,sb,sv))
        throw std::runtime_error("Failed split");
    std::cout << ',' << a1 << ',' << a2 << ',' << b1 << ',' << b2;
    std::cout << ',' << scalars.back() << ',' << markers.back() << ',' << flags.back();
    xyz(vectors.back());
    std::cout << ',' << merged.GetNumVertices() << ',' << merged.GetNumTriangles();
    for (const auto& p : merged.GetCoordsVertices()) xyz(p);
    for (const auto& t : merged.GetIndicesVertices()) xyz(t);
    // The incremental map can leave old face IDs on appended rows.
    Adjacency check;
    if (!merged.ComputeNeighbouringTriangleMap(check)) throw std::runtime_error("Invalid child map");
    for (const auto& row : check) for (int index : row) std::cout << ',' << index;
    auto obj=dir+"/split.obj", stl=dir+"/split.stl";
    if (!Mesh::WriteWavefront(obj,{merged}) || !Mesh::WriteSTL(stl,merged))
        throw std::runtime_error("Writer failed");
    dump(obj, true); dump(stl, false);
    std::cout << '\n';
}

int main(int argc, char** argv) {
    if (argc!=2) return 1;
    std::cout << std::setprecision(17);
    for (int i=0;i<9;++i) run(i,argv[1]);
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$build" -isystem "$eigen" \
    "$tmp/reference.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$tmp" > "$out/mesh-edit.csv"
