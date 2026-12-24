#!/usr/bin/env bash
# Usage: bash vsg-wave.sh BUILD OUT (shared Chrono_core)
# OUT/cpp.csv per sampled corner: stage, time (-1 for fresh grids), corner,
# source vertex, position xyz, face normal xyz, rgba. Last four fields sum
# z/r/g/b over all 15,000 corners. All attributes pass through VSG float casts.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/vsg-wave.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
demo="$root/src/demos/vsg/demo_VSG_wave.cpp"
{
    cat <<'CPP'
#include <cmath>
#include <iomanip>
#include <iostream>
#include "chrono/geometry/ChTriangleMeshConnected.h"
using namespace chrono;
CPP
    # Original CPU geometry and per-step update. No renderer or wall clock.
    sed -n '/^std::shared_ptr<ChTriangleMeshConnected> CreateMesh/,/^}/p' "$demo"
    echo 'int main() {'
    sed -n '/^    int n = 51;/,/u0 = trimesh->GetCoordsVertices();/p' "$demo"
    cat <<'CPP'
    std::cout << std::setprecision(17);
    unsigned stage = 0;
    for (double time : {-1., 0., 1.25, 2.5, 5., 7.5, 10.25, -1.}) {
        if (time < 0) {
            trimesh = CreateMesh(L, n);
        } else {
CPP
    sed -n '/double modulation = /,/^        }$/p' "$demo"
    cat <<'CPP'
        }
        // PopulateVisualShapesMutable uses mesh_soup. The two vector accessors
        // share one scratch array, so snapshot the positions first.
        auto positions = trimesh->GetFaceVertices();
        const auto& normals = trimesh->GetFaceNormals();
        const auto& colors = trimesh->GetFaceColors();
        if (positions.size() != 15000 || normals.size() != 15000 || colors.size() != 15000)
            return 1;
        double z = 0, r = 0, g = 0, b = 0;
        for (size_t i = 0; i < positions.size(); ++i) {
            z += float(positions[i].z());
            r += colors[i].R;
            g += colors[i].G;
            b += colors[i].B;
        }
        for (int i : {0, 1, 2, 3, 4, 5, 3674, 3675, 3750, 7310, 7648, 8910, 11248, 14999}) {
            std::cout << stage << ',' << time << ',' << i << ',' << trimesh->GetIndicesVertices()[i / 3][i % 3];
            for (const auto& v : {positions[i], normals[i]})
                std::cout << ',' << float(v.x()) << ',' << float(v.y()) << ',' << float(v.z());
            std::cout << ',' << colors[i].R << ',' << colors[i].G << ',' << colors[i].B << ",1,"
                      << z << ',' << r << ',' << g << ',' << b << '\n';
        }
        ++stage;
    }
}
CPP
} > "$tmp/wave.cpp"
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$build" -isystem "$eigen" \
    "$tmp/wave.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/wave"
"$tmp/wave" > "$out/cpp.csv"
