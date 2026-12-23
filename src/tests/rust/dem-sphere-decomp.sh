#!/usr/bin/env bash
# MeshSphericalDecomposition<float> of chrono_dem/utils/ChDemSphereDecomp.h on a mesh of five triangles: right,
# equilateral, obtuse and tilted ones, with four scalings, offsets and radii (cases 0 to 3), and on a flat obtuse
# sliver at radius 0.5 (case 4), 0.2358 (case 5) and 0.2853 (case 6). The row loop of the C++ ends only when a row is
# at most 1.5 radii wide; on the sliver the width falls by about 26 radii per row and grows again past the apex, so at
# radius 0.2357, 0.2854, 0.21, 0.35 or 0.02 no row lands in that window and the C++ allocates until std::bad_alloc.
# Run: dem-sphere-decomp.sh BUILD OUT   (BUILD is the Chrono_core shared build; the template uses ChTriangleMeshConnected)
# Rows: 0, case, sphere count; then 1, case, index, x, y, z for each centre.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=${CXX:-$(setting CMAKE_CXX_COMPILER)}
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/dem-sphere-decomp.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/mesh.obj" <<'OBJ'
v 0 0 0
v 4 0 0
v 0 4 0
v 10 0 0
v 13 0 0
v 11.5 2.598076211353316 0
v 20 0 0
v 26 0 0
v 21 1 0
v 30 0 0
v 38 0 0
v 34 0.6 0
v 0 10 1
v 3 10 4
v 0 13 2.5
v 1 1 1
v 2.5 1.2 1.1
v 1.3 2.9 0.4
f 1 2 3
f 4 5 6
f 7 8 9
f 13 14 15
f 16 17 18
OBJ
printf 'v 30 0 0\nv 38 0 0\nv 34 0.6 0\nf 1 2 3\n' > "$tmp/sliver.obj"
cat > "$tmp/main.cpp" <<'CPP'
#include <cstdio>
#include "chrono_dem/utils/ChDemSphereDecomp.h"
using namespace chrono;
int main(int argc, char** argv) {
    struct Case { ChVector3f scaling, offset; float radius; };
    const Case cases[] = {{{1, 1, 1}, {0, 0, 0}, 0.5f},
                          {{1, 1, 1}, {0, 0, 0}, 0.21f},
                          {{2, 0.5f, 1.5f}, {0.3f, -1.25f, 2}, 0.35f},
                          {{0.1f, 0.1f, 0.1f}, {5, 5, 5}, 0.02f},
                          {{1, 1, 1}, {0, 0, 0}, 0.5f},
                          {{1, 1, 1}, {0, 0, 0}, 0.2358f},
                          {{1, 1, 1}, {0, 0, 0}, 0.2853f}};
    for (int c = 0; c < 7; c++) {
        auto p = dem::MeshSphericalDecomposition<float>(argv[c < 4 ? 1 : 2], cases[c].scaling, cases[c].offset,
                                                        cases[c].radius);
        std::printf("0,%d,%zu\n", c, p.size());
        for (size_t i = 0; i < p.size(); i++)
            std::printf("1,%d,%zu,%.9g,%.9g,%.9g\n", c, i, p[i].x(), p[i].y(), p[i].z());
    }
}
CPP
"$compiler" -std=c++17 -O2 -g0 -DNDEBUG -ffp-contract=off -DChApiEXPORT= -DChApiIMPORT= -I"$root/src" -I"$build" \
    -isystem "$eigen" "$tmp/main.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/main"
"$tmp/main" "$tmp/mesh.obj" "$tmp/sliver.obj" > "$out/dem-sphere-decomp.csv"
