#!/usr/bin/env bash
# bash connected-wavefront.sh BUILD OUT [PORTABLE_REWRITE.obj]
# Exact mixed-mesh OBJ comparison including C++ stream formatting.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/connected-wavefront.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/geometry/ChTriangleMeshConnected.h"
#include <iomanip>
#include <iostream>
#include <stdexcept>
using namespace chrono;
using Mesh = ChTriangleMeshConnected;
void dump(unsigned step, const Mesh& mesh) {
    if (mesh.GetType() != ChGeometry::Type::TRIANGLEMESH_CONNECTED)
        throw std::runtime_error("wrong geometry type");
    std::cout << std::setprecision(17) << step << ',' << mesh.GetNumVertices()
              << ',' << mesh.GetNumNormals() << ',' << mesh.GetNumTriangles()
              << ',' << mesh.GetIndicesNormals().size();
    auto triples = [](const auto& values) {
        for (auto& v : values)
            std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
    };
    triples(mesh.GetCoordsVertices());
    triples(mesh.GetCoordsNormals());
    triples(mesh.GetIndicesVertices());
    triples(mesh.GetIndicesNormals());
    std::cout << '\n';
}
int main(int argc, char** argv) {
    if (argc != 3) return 1;
    Mesh mesh;
    dump(0, mesh);
    mesh.GetCoordsVertices() = {{-0.,0,0},{1./3,0,0},{1,1,0},{0,1,0},{1.23e-7,-2.5e8,999999.5}};
    mesh.GetCoordsNormals() = {{0,0,2},{0,-0.0001,1},{-1.234567,0,1}};
    mesh.GetIndicesVertices() = {{0,1,2},{0,2,3}};
    mesh.GetIndicesNormals() = {{2,0,1},{0,2,0}};
    dump(1, mesh);
    std::vector<Mesh> parts{mesh};
    mesh.Clear();
    dump(2, mesh);
    mesh.AddTriangle({0,0,1},{1,0,1},{0,1,1});
    mesh.AddTriangle(ChTriangle({0,1,1},{1,0,1},{1,1,1}));
    dump(3, mesh);
    parts.push_back(mesh);
    mesh.Clear();
    mesh.GetCoordsVertices() = {{1,2,3},{2,2,3},{2,3,3}};
    mesh.GetCoordsNormals() = {{0,0,1},{0.00009999995,0,0.999999}};
    mesh.GetIndicesVertices() = {{2,0,1}};
    mesh.GetIndicesNormals() = {{1,0,1}};
    dump(4, mesh);
    parts.push_back(mesh);
    if (!Mesh::WriteWavefront(argv[1], parts)) return 2;
    if (!mesh.LoadWavefrontMesh(argv[2], true, false)) return 3;
    dump(5, mesh);
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$build" -isystem "$eigen" \
    "$tmp/reference.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$tmp/ref.obj" "${3:-$tmp/ref.obj}" >"$out/connected-wavefront.csv"
if [[ -n ${3:-} ]]; then cmp "$tmp/ref.obj" "$3"; fi
cp "$tmp/ref.obj" "$out/connected-wavefront.obj.txt"
