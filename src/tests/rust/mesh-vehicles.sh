#!/usr/bin/env bash
# bash mesh-vehicles.sh BUILD OUT
# Also write surfaces.csv with C++ face provenance, channel checksums and area.
# Emit one row per mesh-vehicles.txt entry. Vertex, triangle, normal, UV
# and zero-area counts followed by checksums for all six ordered buffers.
set -euo pipefail
build=$(realpath "${1:?Supply a Chrono_core shared build directory}")
mkdir -p "${2:?Supply an output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/vehicles.cpp" <<'CPP'
#include "chrono/geometry/ChTriangleMeshConnected.h"
#include <cstdint>
#include <cstring>
#include <iostream>
#include <array>
#include <iomanip>
#include <fstream>
#include <stdexcept>
#include <string>

using namespace chrono;

// FNV-1a of little-endian double values. Treat both zero signs alike.
template <int width, class Buffer>
uint32_t checksum(const Buffer& values) {
    uint32_t result = 2166136261u;
    for (const auto& row : values) {
        for (int j = 0; j < width; ++j) {
            const double value = row[j];
            uint64_t bits = 0;
            if (value != 0)
                std::memcpy(&bits, &value, sizeof(bits));
            for (int i = 0; i < 8; ++i) {
                result ^= bits & 255u;
                result *= 16777619u;
                bits >>= 8;
            }
        }
    }
    return result;
}

int main(int argc, char** argv) {
    if (argc != 2) return 1;
    std::ofstream surfaces(argv[1]);
    surfaces << std::setprecision(17);
    std::string path;
    while (std::getline(std::cin, path)) {
        auto mesh = ChTriangleMeshConnected::CreateFromWavefrontFile(path, true, true);
        if (!mesh || !mesh->GetNumTriangles())
            throw std::runtime_error("Could not read " + path);
        const auto& vertices = mesh->GetCoordsVertices();
        const auto& faces = mesh->GetIndicesVertices();
        size_t degenerate = 0;
        std::vector<ChVector3i> retained, normals, uv;
        std::vector<std::array<size_t, 1>> source, removed;
        double area = 0;
        for (size_t i = 0; i < faces.size(); ++i) {
            const auto& f = faces[i];
            double value = ChTriangle::CalcArea(vertices[f[0]],vertices[f[1]],vertices[f[2]]);
            area += value;
            if (value == 0) {
                ++degenerate;
                removed.push_back({i});
                continue;
            }
            source.push_back({i});
            retained.push_back(f);
            if (!mesh->GetIndicesNormals().empty()) normals.push_back(mesh->GetIndicesNormals().at(i));
            if (!mesh->GetIndicesUV().empty()) uv.push_back(mesh->GetIndicesUV().at(i));
        }
        surfaces << retained.size() << ',' << checksum<1>(source) << ',' << checksum<1>(removed)
                 << ',' << checksum<3>(retained) << ',' << checksum<3>(normals)
                 << ',' << checksum<3>(uv) << ',' << area << '\n';
        std::cout << vertices.size() << ',' << faces.size() << ',' << mesh->GetNumNormals()
                  << ',' << mesh->GetCoordsUV().size() << ',' << degenerate
                  << ',' << checksum<3>(vertices) << ',' << checksum<3>(faces)
                  << ',' << checksum<3>(mesh->GetCoordsNormals()) << ',' << checksum<3>(mesh->GetIndicesNormals())
                  << ',' << checksum<2>(mesh->GetCoordsUV()) << ',' << checksum<3>(mesh->GetIndicesUV()) << '\n';
    }
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$build" -isystem "$eigen" \
    "$out/vehicles.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/vehicles"
cd "$root"
"$out/vehicles" "$out/surfaces.csv" < rust/tests/mesh-vehicles.txt > "$out/cpp.csv"
