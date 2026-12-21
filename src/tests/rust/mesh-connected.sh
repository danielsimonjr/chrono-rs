#!/usr/bin/env bash
# bash mesh-connected.sh BUILD OUT
# ChTriangleMeshConnected operations, one record per mesh. All IDs zero based.
# id, tolerance, offset, scale (zero skips mass), input nv, nf, vertices, faces,
# merge count, compact vertices, remapped faces, neighbor status, nf*4 neighbor
# rows, then (wing status, count, count*4) with and without boundary edges,
# unit face normals, vertex means, offset vertices, optionally two tensors
# (mass, center, row-major inertia) about origin then centroid.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/mesh-connected.XXXXXXXX")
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

void run(int id, Mesh mesh, double tol, double offset, double scale = 0) {
    std::cout << id;
    emit(tol); emit(offset); emit(scale);
    emit(mesh.GetNumVertices()); emit(mesh.GetNumTriangles());
    geometry(mesh);
    emit(mesh.RepairDuplicateVertices(tol));
    geometry(mesh);

    std::vector<std::array<int,4>> neighbors;
    emit(mesh.ComputeNeighbouringTriangleMap(neighbors));
    for (const auto& row : neighbors) for (int value : row) emit(value);
    for (bool include_boundary : {true,false}) {
        std::map<std::pair<int,int>, std::pair<int,int>> wings;
        emit(mesh.ComputeWingedEdges(wings, include_boundary));
        emit(wings.size());
        for (auto& [edge, faces] : wings) {
            emit(edge.first); emit(edge.second); emit(faces.first); emit(faces.second);
        }
    }
    // GetAverageNormals accumulates in reusable storage. Use a fresh copy
    // so GetFaceNormals does not seed that temporary buffer.
    const auto& flat = mesh.GetFaceNormals();
    for (size_t i = 0; i < flat.size(); i += 3) xyz(flat[i]);
    Mesh fresh(mesh);
    for (const auto& n : fresh.GetAverageNormals()) xyz(n);
    Mesh moved(mesh);
    if (!moved.MakeOffset(offset)) throw std::runtime_error("Offset failed");
    for (const auto& p : moved.GetCoordsVertices()) xyz(p);
    if (scale != 0) {
        for (bool about_com : {false,true}) {
            double mass;
            ChVector3d center;
            ChMatrix33d inertia;
            mesh.ComputeMassProperties(about_com, mass, center, inertia, scale);
            emit(mass); xyz(center);
            for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) emit(inertia(i,j));
        }
    }
    std::cout << '\n';
}

int main() {
    std::cout << std::setprecision(17);
    const ChVector3d a(1,2,3), b(3,2,3), c(1,5,3), d(1.25,2.5,4);
    Mesh tetra;
    tetra.AddTriangle(a,c,b); tetra.AddTriangle(a,b,d);
    tetra.AddTriangle(a,d,c); tetra.AddTriangle(b,c,d);
    run(0, tetra, 1e-6, .03125, 2);
    Mesh box;
    std::vector<ChVector3d> p = {{-1,-2,0},{2,-2,0},{2,2,0},{-1,2,0},
                                 {-1,-2,1},{2,-2,1},{2,2,1},{-1,2,1}};
    for (auto f : std::vector<ChVector3i>{{0,2,1},{0,3,2},{4,5,6},{4,6,7},
                                         {0,1,5},{0,5,4},{1,2,6},{1,6,5},
                                         {2,3,7},{2,7,6},{3,0,4},{3,4,7}})
        box.AddTriangle(p[f.x()], p[f.y()], p[f.z()]);
    run(1, box, 1e-6, -.125, .5);
    Mesh plate;
    plate.AddTriangle(VNULL,VECT_X,VECT_Y);
    plate.AddTriangle({1.125,0,0},{1,1,0},{0,1.0625,0});
    run(2, plate, .125, .25);
    Mesh flap;
    flap.AddTriangle(VNULL,VECT_X,VECT_Y);
    flap.AddTriangle(VECT_X,VNULL,VECT_Z);
    flap.AddTriangle(VNULL,VECT_X,-VECT_Y);
    run(3, flap, .01, .25);
    Mesh tilted;
    tilted.AddTriangle(VNULL,VECT_X,VECT_Y);
    tilted.AddTriangle(VECT_X,{1,1,.005},VECT_Y);
    run(4, tilted, .01, -.125);
    for (auto& f : tetra.GetIndicesVertices()) std::swap(f.y(),f.z());
    run(5, tetra, .125, -.0625, 1.25);
    run(6, tetra, 0., .0625);
    Mesh octa;
    octa.GetCoordsVertices()={{1,0,0},{0,1,0},{-1,0,0},{0,-1,0},{0,0,1.25},{.25,0,-1}};
    for (int i=0; i<4; ++i) {
        octa.GetIndicesVertices().push_back({i,(i+1)%4,4});
        octa.GetIndicesVertices().push_back({(i+1)%4,i,5});
    }
    run(7,octa,0,.01,1.);
    Mesh ambiguous;
    // The later point is closer to #3, but #0 is the first within tolerance.
    ambiguous.AddTriangle({-.09375,0,0},VECT_Y,VECT_Z);
    ambiguous.AddTriangle({.0625,0,0},{2,1,0},{2,0,1});
    ambiguous.AddTriangle(VNULL,-VECT_Y,VECT_Z);
    run(8,ambiguous,.125,.01);
    // Symmetric four-face fans have an exact constant-offset solution.
    octa.GetCoordsVertices()[5]={0,0,-1.25};
    run(9,octa,0,.01,1.);
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$build" -isystem "$eigen" \
    "$tmp/reference.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/mesh-connected.csv"
