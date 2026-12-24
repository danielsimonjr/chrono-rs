#!/usr/bin/env bash
# Linux, C++17 and a configured, built Chrono (Chrono_core).
#   bash convex-decomposition.sh /path/to/chrono-build /path/to/output
#
# ChConvexDecompositionVHACD on an L-shaped prism, a torus with an uneven
# tube and data/models/pallet.obj. OUT/convex-decomposition.csv, one row per
# item. Column 1 is the kind, column 2 the mesh or case:
#   0 an input triangle of a mesh: nine corner coordinates.
#   1 a case: mesh, then the SetParameters arguments max_chull_count,
#     max_verts_per_chull, voxel_resolution, min_volume_perc_error,
#     max_recursion_depth and shrink_wrap, then the returned hull count.
#   2 a corner of GetConvexHullResult: hull, xyz, three per triangle.
#   3 a later call of cases 1, 4 and 7 on the same object: case, pass (1 a
#     second ComputeConvexDecomposition, 2 Reset, the same triangles again
#     and a third call), then the returned hull count.
#   4 a corner of such a call: case, pass, hull, xyz.
# OUT/convex-decomposition.chulls and .obj: WriteConvexHullsAsChullsFile and
# WriteConvexHullsAsWavefrontObj of case 0.
set -euo pipefail
build=$(realpath "${1:?Provide a configured Chrono build directory}")
mkdir -p "${2:?Provide a scratch output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
compiler=$(setting CMAKE_CXX_COMPILER)
cat > "$out/convex-decomposition.cpp" <<'CPP'
#include "chrono/collision/ChConvexDecomposition.h"
#include "chrono/geometry/ChTriangleMeshConnected.h"
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
using namespace chrono;
using Mesh = std::vector<ChTriangle>;
void quad(Mesh& m, ChVector3d a, ChVector3d b, ChVector3d c, ChVector3d d) {
    m.push_back(ChTriangle(a, b, c));
    m.push_back(ChTriangle(a, c, d));
}
int main(int, char** argv) {
    std::cout << std::setprecision(17);
    std::vector<Mesh> meshes(3);
    // An L of 2 x 2 x 0.5 with arms 0.75 wide.
    const double l[6][2] = {{0, 0}, {2, 0}, {2, 0.75}, {0.75, 0.75}, {0.75, 2}, {0, 2}};
    auto at = [&](int i, double z) { return ChVector3d(l[i % 6][0], l[i % 6][1], z); };
    for (int i = 0; i < 6; i++) quad(meshes[0], at(i, 0), at(i + 1, 0), at(i + 1, 0.5), at(i, 0.5));
    for (auto [a, b, c] : {std::array<int, 3>{0, 1, 2}, {0, 2, 3}, {0, 3, 4}, {0, 4, 5}}) {
        meshes[0].push_back(ChTriangle(at(a, 0.5), at(b, 0.5), at(c, 0.5)));
        meshes[0].push_back(ChTriangle(at(a, 0), at(c, 0), at(b, 0)));
    }
    const int n = 20, m = 8;
    auto torus = [&](int i, int j) {
        double u = CH_2PI * (i % n) / n, v = CH_2PI * (j % m) / m;
        double r = 0.25 + 0.08 * std::cos(3 * u), R = 1 + r * std::cos(v);
        return ChVector3d(R * std::cos(u), 1.3 * R * std::sin(u), r * std::sin(v) + 0.1 * std::sin(2 * u));
    };
    for (int i = 0; i < n; i++)
        for (int j = 0; j < m; j++) quad(meshes[1], torus(i, j), torus(i + 1, j), torus(i + 1, j + 1), torus(i, j + 1));
    auto pallet = ChTriangleMeshConnected::CreateFromWavefrontFile(std::string(argv[2]) + "/data/models/pallet.obj", false, false);
    for (unsigned i = 0; i < pallet->GetNumTriangles(); i++) meshes[2].push_back(pallet->GetTriangle(i));
    for (size_t k = 0; k < meshes.size(); k++)
        for (auto& t : meshes[k]) {
            std::cout << 0 << ',' << k;
            for (auto& p : {t.p1, t.p2, t.p3}) std::cout << ',' << p.x() << ',' << p.y() << ',' << p.z();
            std::cout << '\n';
        }
    struct Case {
        int mesh;
        unsigned hulls, vertices, resolution;
        double error;
        unsigned depth;
        bool shrink;
    };
    const Case cases[] = {{0, 256, 64, 1000, 1, 10, true}, {0, 2, 64, 1000, 1, 10, true},   {0, 256, 64, 40000, 2, 3, false},
                          {1, 256, 64, 1000, 1, 10, true}, {1, 12, 16, 1000, 1, 10, true},  {1, 30, 64, 30000, 2, 6, false},
                          {2, 256, 64, 1000, 1, 10, true}, {2, 9, 64, 1000, 1, 10, true},   {2, 16, 24, 30000, 5, 8, true}};
    int row = 0;
    for (const Case& c : cases) {
        ChConvexDecompositionVHACD d;
        for (auto& t : meshes[c.mesh]) static_cast<ChConvexDecomposition&>(d).AddTriangle(t);
        d.SetParameters(c.hulls, c.vertices, c.resolution, c.error, c.depth, c.shrink);
        unsigned count = d.ComputeConvexDecomposition();
        std::cout << 1 << ',' << row << ',' << c.mesh << ',' << c.hulls << ',' << c.vertices << ',' << c.resolution << ',' << c.error << ','
                  << c.depth << ',' << c.shrink << ',' << count << '\n';
        for (unsigned h = 0; h < count; h++) {
            std::vector<ChVector3d> corners;
            if (!d.GetConvexHullResult(h, corners)) return 1;
            for (auto& p : corners) std::cout << 2 << ',' << row << ',' << h << ',' << p.x() << ',' << p.y() << ',' << p.z() << '\n';
        }
        if (row == 1 || row == 4 || row == 7)
            for (int pass = 1; pass <= 2; pass++) {
                if (pass == 2) {
                    d.Reset();
                    for (auto& t : meshes[c.mesh]) static_cast<ChConvexDecomposition&>(d).AddTriangle(t);
                }
                unsigned again = d.ComputeConvexDecomposition();
                std::cout << 3 << ',' << row << ',' << pass << ',' << again << '\n';
                for (unsigned h = 0; h < again; h++) {
                    std::vector<ChVector3d> corners;
                    if (!d.GetConvexHullResult(h, corners)) return 1;
                    for (auto& p : corners)
                        std::cout << 4 << ',' << row << ',' << pass << ',' << h << ',' << p.x() << ',' << p.y() << ',' << p.z() << '\n';
                }
            }
        if (row++ == 0) {
            std::ofstream chulls(std::string(argv[1]) + "/convex-decomposition.chulls"), obj(std::string(argv[1]) + "/convex-decomposition.obj");
            d.WriteConvexHullsAsChullsFile(chulls);
            d.WriteConvexHullsAsWavefrontObj(obj);
        }
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O2 -DNDEBUG -I"$root/src" -I"$build" -isystem "$eigen" \
    -isystem "$root/src/chrono_thirdparty/yaml-cpp/include" \
    "$out/convex-decomposition.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/convex-decomposition"
"$out/convex-decomposition" "$out" "$root" > "$out/convex-decomposition.csv"
