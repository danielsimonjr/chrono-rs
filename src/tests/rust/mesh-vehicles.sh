#!/usr/bin/env bash
# bash mesh-vehicles.sh BUILD OUT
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

int main() {
    std::string path;
    while (std::getline(std::cin, path)) {
        auto mesh = ChTriangleMeshConnected::CreateFromWavefrontFile(path, true, true);
        if (!mesh || !mesh->GetNumTriangles())
            throw std::runtime_error("Could not read " + path);
        const auto& vertices = mesh->GetCoordsVertices();
        const auto& faces = mesh->GetIndicesVertices();
        size_t degenerate = 0;
        for (const auto& f : faces) {
            auto edge = vertices[f[1]] - vertices[f[0]];
            if (edge.Cross(vertices[f[2]] - vertices[f[0]]).Length2() == 0)
                ++degenerate;
        }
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
"$out/vehicles" < rust/tests/mesh-vehicles.txt > "$out/cpp.csv"
