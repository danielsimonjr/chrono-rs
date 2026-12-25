#!/usr/bin/env bash
# Usage: bash src/tests/rust/fea-ffrf-surface.sh BUILD OUT (shared Chrono_core)
# ffrf_surface::SurfaceBuilder (ChFfrfSurface.h) and ffrf_tolerances::ScaleOperator (ChFfrfTolerances.h).
# Headerless OUT/fea-ffrf-surface.csv, one case per row, inputs then results, 17 significant digits:
#   0,case,n,positions(3n),F,faces(F x [n0,n1,n2,n3,num,cx,cy,cz]),T,triangles(3T)   (AddSolidFace, Build)
#   1,case,n,positions(3n),E,tetrahedra(4E),T,triangles(3T)                            (AddTetrahedron, Build)
#   2,case,size,nnz,entries(nnz x [row,col,value]),inverse_scale(size),entries(nnz x [row,col,scaled])  (ScaleOperator)
# Cases: one tetrahedron in both node orders, tetrahedra sharing faces, a cube of five tetrahedra, two hexahedra
# sharing a face with faces given in both turns, a face shared by three elements, an empty builder, mixed faces.
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/fea-ffrf-surface.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/surface.cpp" <<'CPP'
#include <array>
#include <iomanip>
#include <iostream>
#include <vector>
#include "chrono/fea/ChFfrfSurface.h"
#include "chrono/fea/ChFfrfTolerances.h"

using namespace chrono;
using namespace chrono::fea;
using Tri = std::vector<std::array<unsigned int, 3>>;

ChMatrixDynamic<> Positions(const std::vector<std::array<double, 3>>& p) {
    ChMatrixDynamic<> m(p.size(), 3);
    for (size_t i = 0; i < p.size(); ++i)
        for (int k = 0; k < 3; ++k)
            m(i, k) = p[i][k] + 1e-3 * std::sin(1.7 * i + 0.9 * k);  // break symmetry, keep the cells valid
    return m;
}

void PutPositions(const ChMatrixDynamic<>& m) {
    std::cout << ',' << m.rows();
    for (int i = 0; i < m.rows(); ++i)
        for (int k = 0; k < 3; ++k)
            std::cout << ',' << m(i, k);
}

void PutTriangles(const Tri& t) {
    std::cout << ',' << t.size();
    for (auto& x : t)
        std::cout << ',' << x[0] << ',' << x[1] << ',' << x[2];
    std::cout << '\n';
}

struct Face {
    std::array<unsigned int, 4> n;
    int num;
};

Eigen::Vector3d Center(const ChMatrixDynamic<>& p, const std::vector<unsigned int>& nodes) {
    Eigen::Vector3d c = Eigen::Vector3d::Zero();
    for (auto i : nodes)
        c += p.row(i).transpose() / double(nodes.size());
    return c;
}

int main() {
    std::cout << std::setprecision(17);
    const std::vector<std::array<double, 3>> cube{{0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0},
                                                  {0, 0, 1}, {1, 0, 1}, {1, 1, 1}, {0, 1, 1},
                                                  {2, 0, 0}, {2, 1, 0}, {2, 0, 1}, {2, 1, 1}};
    // Tetrahedron rows.
    std::vector<std::vector<std::array<unsigned int, 4>>> tets{
        {{0, 1, 3, 4}},
        {{0, 3, 1, 4}},
        {{0, 1, 3, 4}, {1, 2, 3, 6}},
        {{0, 1, 2, 5}, {0, 2, 3, 7}, {0, 5, 7, 4}, {2, 7, 5, 6}, {0, 2, 7, 5}},
        {{0, 1, 3, 4}, {1, 3, 4, 6}, {3, 1, 4, 0}},
        {}};
    const auto pos = Positions(cube);
    int row = 0;
    for (auto& set : tets) {
        ffrf_surface::SurfaceBuilder b;
        for (auto& t : set)
            b.AddTetrahedron(t, pos);
        std::cout << 1 << ',' << row++;
        PutPositions(pos);
        std::cout << ',' << set.size();
        for (auto& t : set)
            std::cout << ',' << t[0] << ',' << t[1] << ',' << t[2] << ',' << t[3];
        PutTriangles(b.Build(pos));
    }
    // Face rows: two hexahedra (0-7 and 1,8,9,2,5,10,11,6) sharing the face 1,2,6,5, with outward and inward turns.
    const std::vector<std::vector<unsigned int>> hexes{{0, 1, 2, 3, 4, 5, 6, 7}, {1, 8, 9, 2, 5, 10, 11, 6}};
    auto hex_faces = [](const std::vector<unsigned int>& h, bool flip) {
        std::vector<Face> f{{{h[0], h[3], h[2], h[1]}, 4}, {{h[4], h[5], h[6], h[7]}, 4}, {{h[0], h[1], h[5], h[4]}, 4},
                            {{h[1], h[2], h[6], h[5]}, 4}, {{h[2], h[3], h[7], h[6]}, 4}, {{h[3], h[0], h[4], h[7]}, 4}};
        if (flip)
            for (size_t i = 0; i < f.size(); i += 2)
                std::reverse(f[i].n.begin(), f[i].n.begin() + 4);
        return f;
    };
    std::vector<std::vector<std::pair<Face, int>>> cases;  // face and owning element index
    for (bool flip : {false, true}) {
        std::vector<std::pair<Face, int>> c;
        for (int e = 0; e < 2; ++e)
            for (auto& f : hex_faces(hexes[e], flip ^ (e == 1)))
                c.push_back({f, e});
        cases.push_back(c);
    }
    // A triangle shared by three elements (all dropped), one shared by two (dropped), and a lone triangle and
    // quadrilateral in both turns.
    cases.push_back({{{{0, 1, 3, 0}, 3}, 0}, {{{3, 1, 0, 0}, 3}, 1}, {{{1, 0, 3, 0}, 3}, 2}, {{{4, 5, 6, 0}, 3}, 0},
                     {{{6, 5, 4, 0}, 3}, 1}, {{{8, 9, 11, 0}, 3}, 2}, {{{11, 9, 8, 0}, 3}, 3}, {{{8, 10, 11, 9}, 4}, 0},
                     {{{0, 1, 3, 2}, 3}, 3}});
    cases.push_back({});
    const std::vector<std::vector<unsigned int>> owners{hexes[0], hexes[1], {0, 1, 3, 4}, {2, 6, 7, 3}};
    for (auto& c : cases) {
        ffrf_surface::SurfaceBuilder b;
        std::cout << 0 << ',' << row++;
        PutPositions(pos);
        std::cout << ',' << c.size();
        for (auto& [f, e] : c) {
            const auto center = Center(pos, owners[e]);
            b.AddSolidFace(f.n, f.num, center);
            std::cout << ',' << f.n[0] << ',' << f.n[1] << ',' << f.n[2] << ',' << f.n[3] << ',' << f.num << ',' << center.x() << ','
                      << center.y() << ',' << center.z();
        }
        PutTriangles(b.Build(pos));
    }
    // ScaleOperator on a 7 x 7 operator with rotational rows scaled by 1/L.
    for (double length : {1.0, 0.37, 12.5}) {
        const int size = 7;
        std::vector<Eigen::Triplet<double>> t;
        for (int i = 0; i < size; ++i)
            for (int j = 0; j < size; ++j)
                if ((i + 2 * j) % 3 != 1)
                    t.emplace_back(i, j, std::cos(1.3 * i - 0.7 * j) * (i == j ? 10 : 1) * (1 + length));
        ChSparseMatrix a(size, size);
        a.setFromTriplets(t.begin(), t.end());
        Eigen::VectorXd s = Eigen::VectorXd::Ones(size);
        s.segment(3, 3).setConstant(1 / length);
        s[6] = 0.1 * length;
        const auto scaled = ffrf_tolerances::ScaleOperator(a, s);
        std::cout << 2 << ',' << row++ << ',' << size << ',' << a.nonZeros();
        for (int o = 0; o < a.outerSize(); ++o)
            for (ChSparseMatrix::InnerIterator e(a, o); e; ++e)
                std::cout << ',' << e.row() << ',' << e.col() << ',' << e.value();
        for (int i = 0; i < size; ++i)
            std::cout << ',' << s[i];
        for (int o = 0; o < scaled.outerSize(); ++o)
            for (ChSparseMatrix::InnerIterator e(scaled, o); e; ++e)
                std::cout << ',' << e.row() << ',' << e.col() << ',' << e.value();
        std::cout << '\n';
    }
}
CPP
"$compiler" -std=c++17 -O2 -I"$root/src" -I"$build" -I"$eigen" ${CPATH:+-I"$CPATH"} "$tmp/surface.cpp" \
    -o "$tmp/surface"
"$tmp/surface" > "$out/fea-ffrf-surface.csv"
