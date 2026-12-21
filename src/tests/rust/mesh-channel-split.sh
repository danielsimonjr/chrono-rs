#!/usr/bin/env bash
# bash mesh-channel-split.sh BUILD OUT
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/mesh-channel-split.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/geometry/ChTriangleMeshConnected.h"
#include <iostream>
#include <iomanip>
#include <stdexcept>
using namespace chrono;
using Mesh=ChTriangleMeshConnected;

// IDs 0-1 shared, 2-3 refinement, 4 separate UV islands, 5 boundary.
template<class V>
void xyz(const V& v) { std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z(); }

void run(int mode) {
    Mesh m;
    m.GetCoordsVertices()={{0,0,0},{1,0,0},{0,1,0},{1,1,0}};
    m.GetIndicesVertices()={{0,1,2},{1,3,2}};
    m.GetCoordsNormals()={{0,0,1},{1,0,1},{0,1,1},{1,1,1}};
    m.GetCoordsUV()={{0,0},{1,0},{0,1},{1,1}};
    m.GetCoordsColors()={{1,0,0},{0,1,0},{0,0,1},{1,1,1}};
    if (mode%2==1) {
        m.GetIndicesNormals()=m.GetIndicesVertices();
        m.GetIndicesUV()=m.GetIndicesVertices();
        m.GetIndicesColors()=m.GetIndicesVertices();
    }
    if (mode==4) {
        m.GetCoordsUV().push_back({3,0});
        m.GetCoordsUV().push_back({1,4});
        m.GetIndicesUV()={{0,1,2},{4,3,5}};
    }
    m.GetIndicesMaterials()={4,7};
    std::vector<double> field{0,1,4,9};
    std::vector<std::vector<double>*> sd{&field};
    std::vector<std::vector<int>*> si;
    std::vector<std::vector<bool>*> sb;
    std::vector<std::vector<ChVector3d>*> sv;
    std::vector<int> marked{0,1};
    const bool refine=mode==2 || mode==3;
    for(int pass=0;pass<(refine ? 3:1);pass++) {
        if(refine) {
            m.RefineMeshEdges(marked,.4,nullptr,nullptr,sd,si,sb,sv);
        } else {
            std::vector<std::array<int,4>> neighbors;
            int i,j,k,l;
            if(!m.ComputeNeighbouringTriangleMap(neighbors) ||
               !m.SplitEdge(0,mode==5?-1:1,mode==5?2:1,2,i,j,k,l,neighbors,sd,si,sb,sv))
                throw std::runtime_error("SplitEdge rejected");
            marked={i,j};
            if(k>=0) {marked.push_back(k);marked.push_back(l);}
        }
        std::cout << mode << ',' << pass << ',' << m.GetNumVertices() << ',' << m.GetNumTriangles()
                  << ',' << m.GetNumNormals() << ',' << m.GetIndicesNormals().size()
                  << ',' << m.GetCoordsUV().size() << ',' << m.GetIndicesUV().size()
                  << ',' << m.GetCoordsColors().size() << ',' << m.GetIndicesColors().size()
                  << ',' << m.GetIndicesMaterials().size() << ',' << marked.size();
        for (auto v:m.GetCoordsVertices()) xyz(v);
        for (auto v:m.GetIndicesVertices()) xyz(v);
        for (auto v:m.GetCoordsNormals()) xyz(v);
        for (auto v:m.GetIndicesNormals()) xyz(v);
        for (auto v:m.GetCoordsUV()) std::cout << ',' << v.x() << ',' << v.y();
        for (auto v:m.GetIndicesUV()) xyz(v);
        for (auto c:m.GetCoordsColors()) std::cout << ',' << c.R << ',' << c.G << ',' << c.B;
        for (auto v:m.GetIndicesColors()) xyz(v);
        for (auto v:m.GetIndicesMaterials()) std::cout << ',' << v;
        for (auto v:marked) std::cout << ',' << v;
        for (auto v:field) std::cout << ',' << v;
        std::cout << '\n';
    }
}

int main() {
    std::cout << std::setprecision(17);
    for (int i=0;i<6;++i) run(i);
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$build" -isystem "$eigen" \
    "$tmp/reference.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" >"$out/mesh-channel-split.csv"
