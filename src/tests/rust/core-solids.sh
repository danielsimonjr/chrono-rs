#!/usr/bin/env bash
# Usage: bash core-solids.sh BUILD OUT (shared Chrono_core)
# OUT/cpp.csv, one row per sample. Column 1 is the kind, column 2 the case:
#   0 ChBox, 1 ChSphere, 2 ChCylinder, 3 ChCapsule: three dimensions (lengths, radius, or
#     radius and height, zero padded), GetVolume, GetGyration diagonal, the sum of its
#     off-diagonal magnitudes, GetBoundingBox min and max, GetBoundingSphereRadius.
#   4 ChBox::Evaluate: u, v, w, point.
#   5 ChAABB and ChIntAABB results: six values (min and max, or center and size) and IsInverted.
#   6 ChOverlapTestAABB on the box (0,1,2)-(3,4,5): 0 IsInto with a point padded by zeros,
#     or 1 IsOverlap with a box, then the result.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/solids.cpp" <<'CPP'
#include <cmath>
#include <iomanip>
#include <iostream>
#include "chrono/geometry/ChBox.h"
#include "chrono/geometry/ChCapsule.h"
#include "chrono/geometry/ChCylinder.h"
#include "chrono/geometry/ChSphere.h"

using namespace chrono;

static void solid(int kind, int c, ChVector3d dims, const ChVolume& s) {
    ChMatrix33<> J = s.GetGyration();
    double off = std::abs(J(0, 1)) + std::abs(J(0, 2)) + std::abs(J(1, 0)) + std::abs(J(1, 2)) + std::abs(J(2, 0)) +
                 std::abs(J(2, 1));
    ChAABB b = s.GetBoundingBox();
    std::cout << kind << ',' << c << ',' << dims.x() << ',' << dims.y() << ',' << dims.z() << ',' << s.GetVolume()
              << ',' << J(0, 0) << ',' << J(1, 1) << ',' << J(2, 2) << ',' << off << ',' << b.min.x() << ','
              << b.min.y() << ',' << b.min.z() << ',' << b.max.x() << ',' << b.max.y() << ',' << b.max.z() << ','
              << s.GetBoundingSphereRadius() << '\n';
}
static void box6(int c, const ChVector3d& a, const ChVector3d& b, bool inverted) {
    std::cout << 5 << ',' << c << ',' << a.x() << ',' << a.y() << ',' << a.z() << ',' << b.x() << ',' << b.y() << ','
              << b.z() << ',' << inverted << '\n';
}
static void ibox(int c, const ChIntAABB& a) {
    box6(c, ChVector3d(a.min.x(), a.min.y(), a.min.z()), ChVector3d(a.max.x(), a.max.y(), a.max.z()), a.IsInverted());
}

int main() {
    std::cout << std::setprecision(17);
    ChVector3d lengths[] = {{1, 2, 3}, {0.25, 4, 0.5}, {2, 2, 2}};
    for (int c = 0; c < 3; c++) {
        ChBox box(lengths[c]);
        solid(0, c, lengths[c], box);
        // Evaluate maps [0,1] to half of each side (ChBox.cpp uses hlen, not the length).
        for (auto uvw : {ChVector3d(0, 0, 0), ChVector3d(1, 1, 1), ChVector3d(0.5, 0.25, 0.75), ChVector3d(-1, 2, 0.5)})
            std::cout << 4 << ',' << c << ',' << uvw.x() << ',' << uvw.y() << ',' << uvw.z() << ','
                      << box.Evaluate(uvw.x(), uvw.y(), uvw.z()).x() << ','
                      << box.Evaluate(uvw.x(), uvw.y(), uvw.z()).y() << ','
                      << box.Evaluate(uvw.x(), uvw.y(), uvw.z()).z() << '\n';
    }
    double radii[] = {0.5, 1.75, 3};
    for (int c = 0; c < 3; c++)
        solid(1, c, {radii[c], 0, 0}, ChSphere(radii[c]));
    double rh[][2] = {{0.5, 2}, {1.5, 0.25}, {1, 1}};
    for (int c = 0; c < 3; c++)
        solid(2, c, {rh[c][0], rh[c][1], 0}, ChCylinder(rh[c][0], rh[c][1]));
    for (int c = 0; c < 3; c++)
        solid(3, c, {rh[c][0], rh[c][1], 0}, ChCapsule(rh[c][0], rh[c][1]));

    ChAABB empty;
    box6(0, empty.min, empty.max, empty.IsInverted());
    ChAABB a({0, 1, 2}, {3, 4, 5}), b({-1, 2, 0}, {1, 6, 1});
    box6(1, a.Center(), a.Size(), a.IsInverted());
    ChAABB u = a + b;
    box6(2, u.min, u.max, u.IsInverted());
    ChAABB p = a;
    p += ChVector3d(7, -1, 3);
    box6(3, p.min, p.max, p.IsInverted());
    ChAABB f = a.Inflate({0.5, 1, 0.25});
    box6(4, f.min, f.max, f.IsInverted());
    ChFramed frame({1, -2, 0.5}, ChQuaterniond(0.8, 0.2, -0.4, 0.4).GetNormalized());
    ChAABB t = a.Transform(frame);
    box6(5, t.min, t.max, t.IsInverted());
    // Partially inverted: IsInverted compares all three axes, so Transform proceeds.
    ChAABB partial({0, 0, 0}, {1, -1, 1});
    ChAABB pt = partial.Transform(frame);
    box6(6, partial.min, partial.max, partial.IsInverted());
    box6(7, pt.min, pt.max, pt.IsInverted());
    ChAABB et = empty.Transform(frame);
    box6(8, et.min, et.max, et.IsInverted());
    ChIntAABB ia({1, -2, 3}, {4, 5, 6});
    ChAABB scaled(ia, 0.25);
    box6(9, scaled.min, scaled.max, scaled.IsInverted());
    ChIntAABB iempty;
    ibox(10, iempty);
    ChIntAABB ib = ia;
    ib += ChVector3i(7, -3, 4);
    ibox(11, ib);
    ChIntAABB ic = ia + ChIntAABB({-1, 0, 5}, {2, 9, 7});
    ibox(12, ic);
    box6(13, ChVector3d(ia.Size().x(), ia.Size().y(), ia.Size().z()), VNULL, ChIntAABB({0, 0, 0}, {1, -1, 1}).IsInverted());

    // ChGeometry::InflateBoundingBox takes Vmin for both corners.
    ChAABB grown = a;
    ChBox(1, 2, 3).InflateBoundingBox(grown);
    box6(14, grown.min, grown.max, grown.IsInverted());

    ChOverlapTestAABB test(a);
    for (auto q : {ChVector3d(0, 1, 2), ChVector3d(3, 4, 5), ChVector3d(1, 2, 3), ChVector3d(2.999, 3.999, 4.999),
                   ChVector3d(-0.1, 2, 3)})
        std::cout << 6 << ',' << 0 << ',' << q.x() << ',' << q.y() << ',' << q.z() << ",0,0,0," << test.IsInto(q) << '\n';
    for (auto q : {ChAABB({3, 1, 2}, {4, 4, 5}), ChAABB({-1, -1, -1}, {0, 1, 2}), ChAABB({1, 2, 3}, {1.5, 2.5, 3.5}),
                   ChAABB({4, 1, 2}, {5, 4, 5}), ChAABB({0, 1, 2}, {-1, 4, 5}),
                   ChAABB({1, 2, 3}, {0.5, 2.5, 3.5})})
        std::cout << 6 << ',' << 1 << ',' << q.min.x() << ',' << q.min.y() << ',' << q.min.z() << ',' << q.max.x()
                  << ',' << q.max.y() << ',' << q.max.z() << ',' << test.IsOverlap(q) << '\n';
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/solids.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/solids"
"$out/solids" > "$out/cpp.csv"
