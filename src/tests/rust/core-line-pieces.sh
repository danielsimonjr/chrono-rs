#!/usr/bin/env bash
# Usage: bash core-line-pieces.sh BUILD OUT (shared Chrono_core)
# OUT/cpp.csv, one row per sample. Column 1 is the kind:
#   0 ChLineArc: case, t, Evaluate xyz, GetTangent xyz, Length(1).
#   1 ChLineSegment: case, t, Evaluate xyz, Length(0), GetLength(), GetFrame position xyz and
#     rotation matrix by rows.
#   2 ChLinePath after a compiled edit: step, t, sub-line count, GetPathDuration(), durations
#     padded with -1 to four, 1 and Evaluate xyz, or 0,0,0,0 when Evaluate is not finite.
#   3 ChLinePath summary: case, Length(1), GetContinuityMaxError(), GetEndA xyz, GetEndB xyz.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/pieces.cpp" <<'CPP'
#include <cmath>
#include <iomanip>
#include <iostream>
#include <memory>
#include "chrono/geometry/ChLineArc.h"
#include "chrono/geometry/ChLinePath.h"
#include "chrono/geometry/ChLineSegment.h"

using namespace chrono;

static void put(double x) {
    std::cout << ',' << x;
}
static void put(const ChVector3d& v) {
    for (int i = 0; i < 3; i++)
        put(v[i]);
}
// A validity flag, then the point or zeros.
static void put_checked(const ChVector3d& v) {
    bool ok = std::isfinite(v.x()) && std::isfinite(v.y()) && std::isfinite(v.z());
    put(ok ? 1. : 0.);
    put(ok ? v : VNULL);
}

int main() {
    std::cout << std::setprecision(17);
    // Arcs: default (zero quaternion origin), counterclockwise wrap, clockwise wrap,
    // degree setters and a zero sweep.
    std::vector<ChLineArc> arcs;
    arcs.emplace_back();
    arcs.emplace_back(ChCoordsysd({1, 2, 3}, ChQuaterniond(0.8, 0.6, 0, 0)), 2., CH_PI_2, 0., true);
    arcs.emplace_back(ChCoordsysd({-1, 0.5, 0}, ChQuaterniond(0.6, 0, 0, 0.8)), 1.5, 0., CH_PI_2, false);
    ChLineArc deg(ChCoordsysd(VNULL, QUNIT), 0.75);
    deg.SetAngle1deg(30);
    deg.SetAngle2deg(-45);
    deg.SetCounterclockwise(true);
    arcs.push_back(deg);
    arcs.emplace_back(ChCoordsysd(VNULL, QUNIT), 1., 1., 1., true);
    for (size_t c = 0; c < arcs.size(); c++) {
        for (double t : {0., 0.25, 0.5, 0.75, 1.}) {
            std::cout << 0 << ',' << c << ',' << t;
            put(arcs[c].Evaluate(t));
            put(arcs[c].GetTangent(t));
            put(arcs[c].Length(1));
            std::cout << '\n';
        }
    }
    // Segments: generic, along Y (singular default hint), along -X and degenerate.
    std::vector<ChLineSegment> segs = {ChLineSegment({1, 2, 3}, {4, -2, 5}), ChLineSegment(VNULL, {0, 3, 0}),
                                       ChLineSegment({2, 1, 0}, {-1, 1, 0}), ChLineSegment({1, 1, 1}, {1, 1, 1})};
    for (size_t c = 0; c < segs.size(); c++) {
        for (double t : {-0.5, 0., 0.5, 1., 1.5}) {
            std::cout << 1 << ',' << c << ',' << t;
            put(segs[c].Evaluate(t));
            put(segs[c].Length(0));
            put(segs[c].GetLength());
            ChFrame<> f = segs[c].GetFrame();
            put(f.GetPos());
            for (int i = 0; i < 3; i++)
                for (int j = 0; j < 3; j++)
                    put(f.GetRotMat()(i, j));
            std::cout << '\n';
        }
    }
    // Compiled schedule edits. SetSubLineDurationN writes only end_times[n],
    // InsertSubLine appends a zero duration, and EraseSubLine rebuilds entry 0 only.
    auto seg = [](ChVector3d a, ChVector3d b) { return std::make_shared<ChLineSegment>(a, b); };
    ChLinePath path;
    path.AddSubLine(seg({0, 0, 0}, {1, 0, 0}), 0.5);
    path.AddSubLine(seg({1, 0, 0}, {1, 2, 0}), 1.);
    path.AddSubLine(seg({1, 2, 0}, {1, 2, 3}), 1.5);
    for (int step = 0; step < 6; step++) {
        if (step == 1)
            path.SetSubLineDurationN(0, 0.25);
        if (step == 2)
            path.InsertSubLine(1, seg({5, 5, 5}, {6, 5, 5}), 2.);
        if (step == 3)
            path.EraseSubLine(2);
        if (step == 4)
            path.SetPathDuration(4.);
        if (step == 5)
            path.AddSubLine(seg({1, 2, 3}, {0, 0, 0}), 0.5);
        for (double t : {-0.25, 0., 0.2, 0.5, 0.9, 1.6, 2.5, 3.4, 4.75}) {
            std::cout << 2 << ',' << step << ',' << t << ',' << path.GetSubLinesCount();
            put(path.GetPathDuration());
            for (size_t i = 0; i < 4; i++)
                put(i < path.GetSubLinesCount() ? path.GetSubLineDurationN(i) : -1.);
            put_checked(path.Evaluate(t));
            std::cout << '\n';
        }
    }
    // Summaries: open and closed paths with a wrapped arc and a closing gap.
    for (int c = 0; c < 2; c++) {
        ChLinePath p;
        p.SetClosed(c == 1);
        p.AddSubLine(seg({0, 0, 0}, {2, 0, 0}), 1.);
        p.AddSubLine(std::make_shared<ChLineArc>(ChCoordsysd({2, 1, 0}, QUNIT), 1., -CH_PI_2, CH_PI_2 * 0.5, false), 2.);
        p.AddSubLine(seg({2 + std::sqrt(0.5), 1 + std::sqrt(0.5), 0}, {0, 0.5, 0}), 0.5);
        std::cout << 3 << ',' << c;
        put(p.Length(1));
        put(p.GetContinuityMaxError());
        put(p.GetEndA());
        put(p.GetEndB());
        std::cout << '\n';
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/pieces.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/pieces"
"$out/pieces" > "$out/cpp.csv"
