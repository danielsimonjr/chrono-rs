#!/usr/bin/env bash
# Usage: bash core-delaunay.sh BUILD OUT
# Replay the upstream geometry test and compare raw and connected topology.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/core-delaunay.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
testfile="$root/src/tests/unit_tests/geometry/utest_CH_Delaunay2D.cpp"
cat > "$tmp/probe.cpp" <<'CPP'
#include <algorithm>
#include <array>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include "chrono/geometry/ChDelaunay2D.h"
using namespace chrono;
using Points = std::vector<ChVector3d>;
CPP
# Reuse both original datasets, keeping the comparison independent of Rust.
sed -n '/^static const .* g_points = {/,/};$/p; /^static const .* g_matlab_ref_triangles = {/,/};$/p' "$testfile" >> "$tmp/probe.cpp"
cat >> "$tmp/probe.cpp" <<'CPP'
void sample(int id, const Points& input) {
    std::vector<ChDelaunay2D::Tri> raw;
    ChDelaunay2D::BowyerWatson(input,raw);
    ChTriangleMeshConnected mesh;
    mesh.AddTriangle(VNULL,VECT_X,VECT_Y);
    const bool ok=ChDelaunay2D::Triangulate(input,mesh);
    auto created=ChDelaunay2D::CreateMesh(input);
    if (!created || ok != !raw.empty() || mesh.GetNumTriangles()!=raw.size() ||
        created->GetNumTriangles()!=raw.size() || mesh.GetCoordsVertices().size()!=(ok?input.size():0) ||
        mesh.GetCoordsNormals().size()!=mesh.GetCoordsVertices().size() ||
        mesh.GetIndicesNormals().size()!=raw.size())
        throw std::runtime_error("inconsistent triangle counts");
    for (size_t i=0; i<mesh.GetCoordsVertices().size(); ++i) {
        if (mesh.GetCoordsVertices()[i]!=input[i] || mesh.GetCoordsNormals()[i]!=VECT_Z ||
            created->GetCoordsVertices()[i]!=input[i] || created->GetCoordsNormals()[i]!=VECT_Z)
            throw std::runtime_error("unexpected vertex or normal");
    }
    std::cout << id << ',' << input.size() << ',' << ok << ',' << raw.size();
    for (const auto& p:input)
        std::cout << ',' << p.x() << ',' << p.y() << ',' << p.z();
    std::vector<std::array<int,3>> unoriented;
    for (size_t i=0; i<raw.size(); ++i) {
        const auto& t=raw[i];
        const auto f=mesh.GetIndicesVertices()[i], n=mesh.GetIndicesNormals()[i];
        if (created->GetIndicesVertices()[i]!=f || created->GetIndicesNormals()[i]!=n)
            throw std::runtime_error("CreateMesh topology");
        std::cout << ',' << t.a << ',' << t.b << ',' << t.c
                  << ',' << f.x() << ',' << f.y() << ',' << f.z()
                  << ',' << n.x() << ',' << n.y() << ',' << n.z();
        unoriented.push_back({f.x(),f.y(),f.z()});
        std::sort(unoriented.back().begin(),unoriented.back().end());
    }
    if(id==0) {
        std::sort(unoriented.begin(),unoriented.end());
        auto expected=g_matlab_ref_triangles;
        std::sort(expected.begin(),expected.end());
        if(unoriented!=expected) throw std::runtime_error("MATLAB fixture mismatch");
    }
    std::cout << '\n';
}
int main() {
    std::cout << std::setprecision(17);
    sample(0,g_points);
    sample(1,{VNULL,VECT_X,VECT_Y});
    sample(2,{VNULL,VECT_X,VECT_X+VECT_Y,VECT_Y});
    sample(3,{VECT_Y,VECT_X+VECT_Y,VECT_X,VNULL});
    sample(4,{VNULL,VECT_X,VECT_X+VECT_Y,VECT_Y,VECT_X,{.5,.5,0},VNULL});
    sample(5,{{-1,0,0},{-1,-1,0},{0,1,0},{1,1,0},{.5,-.25,0},{-1,1,0},{0,-1,0},{1,-1,0}});
    sample(6,{});
    sample(7,{VNULL,VECT_X});
    sample(8,{VNULL,VECT_X,VECT_X*2.,VECT_X*3.});
    sample(9,{VECT_Y,VECT_Y,VECT_Y});
    sample(10,{{0,0,0},{1,0,0},{.5,1./1024,0}});
    sample(11,{{0,0,0},{1e-9,0,0},{0,1e-9,0}});
    sample(12,{{0,0,0},{1,0,0},{0,1,0},{1,1,0},{.5,.5,0},{.5,.5+1e-13,0}});
    Points grid;
    for (int j=-3;j<=3;++j) for (int i=-4;i<=4;++i) grid.emplace_back(i*.25,j*.5,0.);
    sample(13,grid);
    Points cloud;
    unsigned state=42;
    auto next=[&](){state=1664525u*state+1013904223u;return (state>>8)/16777216.;};
    for (int i=0;i<100;++i) {
        double x=next(),y=next();
        cloud.emplace_back(x,y,0.);
    }
    sample(14,cloud);
    for(auto& p:cloud) p=p*8.+ChVector3d(-.5,1.,0.);
    sample(15,cloud);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/probe.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/probe"
"$tmp/probe" > "$out/core-delaunay.csv"
