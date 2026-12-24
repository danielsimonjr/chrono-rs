#!/usr/bin/env bash
# Linux, C++17 and a configured, built Chrono (Chrono_core).
#   bash convex-decomposition-hacd.sh /path/to/chrono-build /path/to/output
#
# ChConvexDecompositionHACDv2 on an L-shaped prism, tori with an uneven tube,
# star-shaped prisms, two loose sets of triangles and two pyramids with gaps
# between them.
# OUT/convex-decomposition-hacd.csv, one row per item. Column 1 is the kind,
# column 2 the mesh or case:
#   0 an input triangle of a mesh: nine corner coordinates.
#   1 a case: mesh, whether SetParameters is called, then its arguments
#     max_hull_count, max_merge_hull_count, max_hull_vertices, concavity,
#     small_cluster_threshold and fuse_tolerance, then the returned hull
#     count, the count of a second ComputeConvexDecomposition, and the count
#     after Reset with the same triangles, which returns to the defaults.
#   2 a hull of a case: hull, vertex and triangle count.
#   3 a vertex of GetConvexHullResult into a vector: hull, xyz.
#   4 a triangle of GetConvexHullResult into a mesh: hull, nine corner
#     coordinates.
# OUT/convex-decomposition-hacd.chulls and .obj:
# WriteConvexHullsAsChullsFile and WriteConvexHullsAsWavefrontObj of case 1.
#
# The tolerance of case 7 fuses separate points of the torus.
# The meshes 2 to 9 reach border loops that RepairTJoints closes, faces that
# share an edge with two others, hulls without points and exact side tests
# that NormalizeMantissa (dgGoogol.cpp) spoils. That function shifts by 64
# bits, so the last ones depend on the processor: the values are of x86-64.
set -euo pipefail
build=$(realpath "${1:?Provide a configured Chrono build directory}")
mkdir -p "${2:?Provide a scratch output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
compiler=$(setting CMAKE_CXX_COMPILER)
cat > "$out/convex-decomposition-hacd.cpp" <<'CPP'
#include "chrono/collision/ChConvexDecomposition.h"
#include "chrono/geometry/ChTriangleMeshConnected.h"
#include "chrono/geometry/ChTriangleMeshSoup.h"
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
Mesh el() {
    // An L of 2 x 2 x 0.5 with arms 0.75 wide.
    Mesh mesh;
    const double l[6][2] = {{0, 0}, {2, 0}, {2, 0.75}, {0.75, 0.75}, {0.75, 2}, {0, 2}};
    auto at = [&](int i, double z) { return ChVector3d(l[i % 6][0], l[i % 6][1], z); };
    for (int i = 0; i < 6; i++) quad(mesh, at(i, 0), at(i + 1, 0), at(i + 1, 0.5), at(i, 0.5));
    for (auto [a, b, c] : {std::array<int, 3>{0, 1, 2}, {0, 2, 3}, {0, 3, 4}, {0, 4, 5}}) {
        mesh.push_back(ChTriangle(at(a, 0.5), at(b, 0.5), at(c, 0.5)));
        mesh.push_back(ChTriangle(at(a, 0), at(c, 0), at(b, 0)));
    }
    return mesh;
}
Mesh torus(int n, int m, double scale, int waves) {
    Mesh mesh;
    auto at = [&](int i, int j) {
        double u = CH_2PI * (i % n) / n, v = CH_2PI * (j % m) / m;
        double r = 0.25 + 0.08 * std::cos(waves * u), R = 1 + r * std::cos(v);
        return ChVector3d(scale * R * std::cos(u), scale * 1.3 * R * std::sin(u), scale * (r * std::sin(v) + 0.1 * std::sin(2 * u)));
    };
    for (int i = 0; i < n; i++)
        for (int j = 0; j < m; j++) quad(mesh, at(i, j), at(i + 1, j), at(i + 1, j + 1), at(i, j + 1));
    return mesh;
}
Mesh star(const std::vector<double>& radii, double height) {
    Mesh mesh;
    const int n = (int)radii.size();
    auto at = [&](int i, double z) {
        double a = CH_2PI * (i % n) / n;
        return ChVector3d(radii[i % n] * std::cos(a), radii[i % n] * std::sin(a), z);
    };
    for (int i = 0; i < n; i++) quad(mesh, at(i, 0), at(i + 1, 0), at(i + 1, height), at(i, height));
    for (int i = 0; i < n; i++) {
        mesh.push_back(ChTriangle(ChVector3d(0, 0, height), at(i, height), at(i + 1, height)));
        mesh.push_back(ChTriangle(ChVector3d(0, 0, 0), at(i + 1, 0), at(i, 0)));
    }
    return mesh;
}
// Triangles on a grid of 0.0005, one digit per coordinate.
Mesh loose(const std::string& text) {
    Mesh mesh;
    for (size_t i = 0; i < text.size(); i += 10) {
        auto at = [&](size_t k) { return ChVector3d(text[i + k] - '0', text[i + k + 1] - '0', text[i + k + 2] - '0') * 0.0005; };
        mesh.push_back(ChTriangle(at(0), at(3), at(6)));
    }
    return mesh;
}
// Two pyramids. Points near the edges of the common base leave gaps of slivers
// between them that are too thin to keep, so only the repair connects the two.
Mesh gaps() {
    const std::vector<ChVector3d> p = {
        {0, 0, 0},
        {0.30221392, 0.398329947, 0},
        {-0.398329947, 0.30221392, 0},
        {0, 0, -0.340037642},
        {0.012910174, 0.358640573, -1.865e-06},
        {-0.218612075, 0.326871782, -7.71e-07},
        {-0.30221392, -0.398329947, 0},
        {-0.384449366, 0.201014829, -4.251e-06},
        {-0.380846404, 0.174762747, -2.891e-06},
        {-0.322563942, -0.250010335, -2.62e-07},
        {0.398329947, -0.30221392, 0},
        {-0.227655795, -0.388101061, -1.004e-06},
        {0.387701899, -0.224718141, -4.894e-06},
        {0.386494328, -0.215926983, -3.16e-07},
        {0.362725143, -0.042676746, -2.732e-06}};
    const std::string faces = "abcdebdfedcfbefbfcacgdhcdihdjidgjchicijcjgagkdlgdklglkakbdmkdnmdondbokmnknokob";
    Mesh mesh;
    for (size_t i = 0; i < faces.size(); i += 3) mesh.push_back(ChTriangle(p[faces[i] - 'a'], p[faces[i + 1] - 'a'], p[faces[i + 2] - 'a']));
    return mesh;
}
void add(ChConvexDecompositionHACDv2& d, const Mesh& mesh) {
    for (auto& t : mesh) static_cast<ChConvexDecomposition&>(d).AddTriangle(t);
}
void print(const ChVector3d& p) { std::cout << ',' << p.x() << ',' << p.y() << ',' << p.z(); }
int main(int, char** argv) {
    std::cout << std::setprecision(17);
    const std::vector<Mesh> meshes = {
        el(),
        torus(20, 8, 1, 3),
        torus(10, 6, 0.01, 2),
        torus(8, 6, 0.01, 2),
        star({0.001, 0.0004, 0.001, 0.001, 0.001}, 0.0013206062968093876),
        star({1, 1, 0.7, 1, 0.4, 1}, 0.9500526048449891),
        star({0.4, 0.4, 0.4, 0.4}, 1.7650079728626087),
        loose("220122022 210030122 022303122 122330022 213122303 330122022 220030210 122220213 213122030 213122030 122220303 030022303 220213030 220210330 122330303 220022030 303030220"),
        loose("021033000 000033000 000033121 203033000 000121000 331000203 000203000 000033121 331033203 203021033 033000021 331021203 000331121"),
        gaps(),
    };
    for (size_t k = 0; k < meshes.size(); k++)
        for (auto& t : meshes[k]) {
            std::cout << 0 << ',' << k;
            print(t.p1), print(t.p2), print(t.p3);
            std::cout << '\n';
        }
    struct Case {
        int mesh;
        bool set;
        unsigned hulls, merged, vertices;
        float concavity, small, fuse;
    };
    const Case cases[] = {
        {0, false, 256, 256, 64, 0.2f, 0, 1e-9f},    {0, true, 256, 256, 64, 0.02f, 0, 1e-9f},
        {1, true, 256, 256, 64, 0.2f, 0, 1e-9f},     {1, true, 256, 256, 16, 0.05f, 0, 1e-9f},
        {1, true, 256, 6, 64, 0.05f, 0, 1e-9f},      {1, true, 256, 256, 12, 0.05f, 10, 1e-9f},
        {1, true, 3, 256, 64, 0.001f, 0, 1e-9f},     {1, true, 256, 0, 64, 0.1f, 0, 0.2f},
        {2, true, 1, 256, 64, 0.1f, 1, 1e-9f},       {3, true, 16, 256, 4, 0.5f, 0, 1e-9f},
        {4, true, 2, 1, 16, 0, 5, 1e-9f},            {5, true, 256, 256, 6, 0.001f, 1, 1e-9f},
        {6, true, 2, 4, 6, 0, 1, 1e-9f},             {7, true, 16, 4, 8, 0.001f, 30, 1e-9f},
        {8, true, 256, 256, 4, 0.1f, 0, 1e-9f},      {9, true, 1, 256, 16, 0.2f, 0, 1e-9f},
    };
    int row = 0;
    for (const Case& c : cases) {
        ChConvexDecompositionHACDv2 d;
        add(d, meshes[c.mesh]);
        // The progress text would go to the output.
        if (c.set) {
            d.SetParameters(c.hulls, c.merged, c.vertices, c.concavity, c.small, c.fuse, false);
        } else {
            std::cout.setstate(std::ios::failbit);
        }
        unsigned count = d.ComputeConvexDecomposition();
        std::cout.clear();
        for (unsigned h = 0; h < count; h++) {
            std::vector<ChVector3d> points;
            ChTriangleMeshSoup mesh;
            if (!d.GetConvexHullResult(h, points) || !d.GetConvexHullResult(h, mesh)) return 1;
            std::cout << 2 << ',' << row << ',' << h << ',' << points.size() << ',' << mesh.GetNumTriangles() << '\n';
            for (auto& p : points) {
                std::cout << 3 << ',' << row << ',' << h;
                print(p);
                std::cout << '\n';
            }
            for (unsigned i = 0; i < mesh.GetNumTriangles(); i++) {
                auto t = mesh.GetTriangle(i);
                std::cout << 4 << ',' << row << ',' << h;
                print(t.p1), print(t.p2), print(t.p3);
                std::cout << '\n';
            }
        }
        if (row == 1) {
            std::ofstream chulls(std::string(argv[1]) + "/convex-decomposition-hacd.chulls");
            std::ofstream obj(std::string(argv[1]) + "/convex-decomposition-hacd.obj");
            d.WriteConvexHullsAsChullsFile(chulls);
            d.WriteConvexHullsAsWavefrontObj(obj);
        }
        std::cout.setstate(std::ios::failbit);
        unsigned again = d.ComputeConvexDecomposition();
        d.Reset();
        add(d, meshes[c.mesh]);
        unsigned reset = d.ComputeConvexDecomposition();
        std::cout.clear();
        std::cout << 1 << ',' << row << ',' << c.mesh << ',' << c.set << ',' << c.hulls << ',' << c.merged << ',' << c.vertices << ','
                  << c.concavity << ',' << c.small << ',' << c.fuse << ',' << count << ',' << again << ',' << reset << '\n';
        row++;
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O2 -DNDEBUG -I"$root/src" -I"$build" -isystem "$eigen" \
    -isystem "$root/src/chrono_thirdparty/yaml-cpp/include" \
    "$out/convex-decomposition-hacd.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/convex-decomposition-hacd"
"$out/convex-decomposition-hacd" "$out" > "$out/convex-decomposition-hacd.csv"
