#!/usr/bin/env bash
# Usage: bash assets-point-point.sh BUILD OUT
# ChVisualShapeSegment, ChVisualShapeSpring and ChVisualShapeRotSpring updated from a
# ChLinkTSDA and a ChLinkRSDA of the real classes. One row per update, 17 digits:
#   case, kind (0 segment, 1 spring, 2 rotational spring), radius, resolution, turns,
#   geometry updates disabled, point 1, point 2 (absolute; for kind 2 the RSDA angle, then
#   zeros), frame position, frame rotation (w, x, y, z), GetPoint1Abs, GetPoint2Abs
#   (zeros for kind 2), the number of line segments, then the end points of each segment
#   in the frame of the shape.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/assets-point-point.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <memory>
#include <vector>
#include "chrono/assets/ChVisualShapePointPoint.h"
#include "chrono/geometry/ChLinePath.h"
#include "chrono/geometry/ChLineSegment.h"
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChLinkRSDA.h"
#include "chrono/physics/ChLinkTSDA.h"

using namespace chrono;

static void Vec(const ChVector3d& v) { std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z(); }

static void Lines(const std::shared_ptr<ChLine>& line) {
    std::vector<std::shared_ptr<ChLineSegment>> segments;
    if (auto s = std::dynamic_pointer_cast<ChLineSegment>(line)) {
        segments.push_back(s);
    } else if (auto p = std::dynamic_pointer_cast<ChLinePath>(line)) {
        for (size_t i = 0; i < p->GetSubLinesCount(); i++)
            segments.push_back(std::dynamic_pointer_cast<ChLineSegment>(p->GetSubLineN(i)));
    }
    std::cout << ',' << segments.size();
    for (auto& s : segments) {
        Vec(s->pA);
        Vec(s->pB);
    }
    std::cout << '\n';
}

int main() {
    std::cout << std::setprecision(17);
    auto b1 = chrono_types::make_shared<ChBody>();
    auto b2 = chrono_types::make_shared<ChBody>();
    b1->SetPos(ChVector3d(0.5, -1, 2));
    b1->SetRot(QuatFromAngleZ(0.3));
    b2->SetPos(ChVector3d(-1, 2, 0.25));
    b2->SetRot(QuatFromAngleX(-0.7));
    struct Pair { ChVector3d p1, p2; ChFramed frame; };
    const std::vector<Pair> pairs = {
        {ChVector3d(0, 0, 0), ChVector3d(0, 1, 0), ChFramed()},
        {ChVector3d(0.5, -1, 2), ChVector3d(-1, 2, 0.25), ChFramed(ChVector3d(1, 2, 3), QuatFromAngleY(0.4))},
        {ChVector3d(1, 1, 1), ChVector3d(4, 1, 1), ChFramed(ChVector3d(-2, 0, 1), QuatFromAngleZ(-1.2))},
        {ChVector3d(0, 0, 0), ChVector3d(0, 0, -2.5), ChFramed(ChVector3d(0, 0, 0), ChQuaterniond(0.5, 0.5, 0.5, 0.5))},
        {ChVector3d(3, -2, 1), ChVector3d(3, -2, 1), ChFramed()},
    };
    struct Spring { double radius; int resolution; double turns; };
    const std::vector<Spring> springs = {{0.05, 65, 5}, {0.2, 7, 2.5}, {-0.1, 1, 0}, {0.3, 0, 3}};
    int id = 0;
    for (int kind = 0; kind < 2; kind++) {
        for (size_t k = 0; k < (kind == 0 ? 1 : springs.size()); k++) {
            for (int disabled = 0; disabled < (kind == 0 ? 1 : 2); disabled++) {
                std::shared_ptr<ChVisualShapePointPoint> shape;
                Spring s = kind == 0 ? Spring{0, 0, 0} : springs[k];
                if (kind == 0) {
                    shape = chrono_types::make_shared<ChVisualShapeSegment>();
                } else {
                    auto spring = chrono_types::make_shared<ChVisualShapeSpring>(s.radius, s.resolution, s.turns);
                    spring->SetGeometryUpdatesDisabled(disabled == 1);
                    shape = spring;
                }
                for (auto& pair : pairs) {
                    auto tsda = chrono_types::make_shared<ChLinkTSDA>();
                    tsda->Initialize(b1, b2, false, pair.p1, pair.p2);
                    shape->Update(tsda.get(), pair.frame);
                    std::cout << id++ << ',' << kind << ',' << s.radius << ',' << s.resolution << ',' << s.turns << ','
                              << disabled;
                    Vec(pair.p1);
                    Vec(pair.p2);
                    Vec(pair.frame.GetPos());
                    auto q = pair.frame.GetRot();
                    std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
                    Vec(shape->GetPoint1Abs());
                    Vec(shape->GetPoint2Abs());
                    Lines(shape->GetLineGeometry());
                }
            }
        }
    }
    // The rotational spring: the RSDA angle about the Z axis of its frame on body 1.
    for (auto [radius, resolution] : std::vector<std::pair<double, int>>{{0.5, 65}, {1.25, 5}, {0.2, 1}, {0.4, 0}}) {
        auto shape = chrono_types::make_shared<ChVisualShapeRotSpring>(radius, resolution);
        for (double angle : {0.0, 0.75, -2.0, 7.5}) {
            auto a = chrono_types::make_shared<ChBody>();
            auto b = chrono_types::make_shared<ChBody>();
            auto rsda = chrono_types::make_shared<ChLinkRSDA>();
            rsda->Initialize(a, b, ChFramed());
            b->SetRot(QuatFromAngleZ(angle));
            static_cast<ChPhysicsItem*>(rsda.get())->Update(0, UpdateFlags::UPDATE_ALL_NO_VISUAL);
            shape->Update(rsda.get(), ChFramed());
            std::cout << id++ << ',' << 2 << ',' << radius << ',' << resolution << ",0,0," << rsda->GetAngle()
                      << ",0,0,0,0,0,0,0,0,1,0,0,0,0,0,0,0,0,0";
            Lines(shape->GetLineGeometry());
        }
    }
    return 0;
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/cpp.csv"
