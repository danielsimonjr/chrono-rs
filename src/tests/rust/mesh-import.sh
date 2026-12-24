#!/usr/bin/env bash
# bash mesh-import.sh BUILD OUT
# id, binary STL, load normals, load UV, byte/vertex/face/normal/UV counts,
# input bytes, vertices, faces, normals and indices, UV and indices.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/mesh-import.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/geometry/ChTriangleMeshConnected.h"
#include <fstream>
#include <iomanip>
#include <iostream>
#include <iterator>
#include <stdexcept>

using namespace chrono;
using Mesh = ChTriangleMeshConnected;

void dump(int id,const std::string& path,bool stl,bool normals,bool uv) {
    auto mesh = stl ? Mesh::CreateFromSTLFile(path,normals) : Mesh::CreateFromWavefrontFile(path,normals,uv);
    if (!mesh || !mesh->GetNumTriangles()) throw std::runtime_error("Could not load " + path);
    std::ifstream input(path,std::ios::binary);
    std::string bytes((std::istreambuf_iterator<char>(input)), {});
    std::cout << id << ',' << stl << ',' << normals << ',' << uv << ',' << bytes.size()
              << ',' << mesh->GetNumVertices() << ',' << mesh->GetNumTriangles()
              << ',' << mesh->GetNumNormals() << ',' << mesh->GetCoordsUV().size();
    for (unsigned char c:bytes) std::cout << ',' << int(c);
    auto triples=[](const auto& values) {
        for (const auto& v:values) std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
    };
    triples(mesh->GetCoordsVertices());
    triples(mesh->GetIndicesVertices());
    triples(mesh->GetCoordsNormals());
    triples(mesh->GetIndicesNormals());
    for (auto p:mesh->GetCoordsUV()) std::cout << ',' << p.x() << ',' << p.y();
    triples(mesh->GetIndicesUV());
    std::cout << '\n';
}

int main(int argc, char** argv) {
    if (argc!=4) return 1;
    std::cout << std::setprecision(17);
    std::string dir=argv[1];
    dump(0,argv[2],false,true,true);
    auto obj=dir+"/patch.obj";
    std::ofstream(obj, std::ios::binary) <<
        "v 0 0 0\nv 2.1 0 0\nv 2 2 0\nv 1 .6 0\nv 0 2 0\nv 0 0 1\n"
        "vt .1 .75\nvt 1 .5\nvt .25 0\nvn 0 0 2\nvn -.25 0 -1\n"
        "o concave\nf -6/1/1 -5/2/1 -4/-1/1 -3/-2/1 -2/1/1\n"
        "g second\nf 1//-1 6 2/3\n";
    for (int flags=0;flags<4;++flags) dump(1+flags,obj,false,flags&1,flags&2);
    std::ofstream(obj, std::ios::binary) <<
        "v 1 0 0\nv 1 2 0\nv 1 2 2\nv 1 1 .6\nv 1 0 2\nf 5 4 3 2 1\n";
    dump(5,obj,false,true,true);
    auto path=dir+"/patch.stl";
    Mesh patch;
    patch.AddTriangle({3,0,0},{0,2,0},{0,0,1});
    patch.AddTriangle({0,2,0},{3,0,0},{0,0,0});
    if (!Mesh::WriteSTL(path,patch)) return 2;
    // Ignore the first file normal and derive it from the actual points.
    std::fstream file(path,std::ios::in|std::ios::out|std::ios::binary);
    file.seekp(84);
    char zeros[12]={};
    file.write(zeros,12);
    file.close();
    dump(6,path,true,false,false);
    dump(7,path,true,true,false);
    dump(8,argv[3],false,true,true);
    // A folded panel: distinct boundary edges coincide only in XY projection.
    std::ofstream(obj, std::ios::binary) <<
        "v 0 0 0\nv 1 0 0\nv 1 1 0\nv 1 1 1\nv 1 0 1\nv 0 0 1\nf 1 2 3 4 5 6\n";
    dump(9,obj,false,true,true);
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$build" -isystem "$eigen" \
    "$tmp/reference.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
# A checkout with CR LF line endings changes the byte counts, so read copies that end their lines with LF.
tr -d '\r' < "$root/data/models/cube.obj" > "$tmp/cube.obj"
tr -d '\r' < "$root/data/vehicle/artcar/chassis_col.obj" > "$tmp/chassis_col.obj"
timeout 10 "$tmp/reference" "$tmp" "$tmp/cube.obj" "$tmp/chassis_col.obj" > "$out/mesh-import.csv"
