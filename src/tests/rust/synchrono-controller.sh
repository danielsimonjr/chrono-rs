#!/usr/bin/env bash
# Usage: bash synchrono-controller.sh BUILD OUT [FLATBUFFERS_INCLUDE_DIR]
# The free functions of chrono_synchrono/controller/SynControllerFunctions.cpp
# (DistanceToLine, IsInsideBox, Barycentric, IsInsideQuad,
# UpdateInsideBoxFromApproachMessage, UpdateLaneInfoFromMAP,
# GetLaneColorFromMessage) compiled from the real sources against real
# SynMAPMessage, SynApproachMessage and SynSPATMessage objects. Needs a build
# configured with CH_ENABLE_MODULE_VEHICLE (for ChConfigVehicle.h), C++20 and the
# pinned FlatBuffers headers. No MPI, vehicle library or vehicle model.
# synchrono-controller.csv, headerless, one row per call, inputs then outputs:
#   line,px,py,pz,ax,ay,az,bx,by,bz,distance
#   box,px,py,pz,fx,fy,fz,bx,by,bz,width,inside
#   bary,px,py,pz,ax,ay,az,bx,by,bz,cx,cy,cz,u,v,w
#   quad,px,py,pz,(4 corners xyz),inside
#   approach,approach index,px,py,pz,inside,lane,distance
#   map,px,py,pz,inside,lane,approach,intersection,distance
#   spat,intersection,approach,lane,color (0 green, 1 yellow, 2 red)
# The in/out arguments start at lane -7, approach -8, intersection -9 and
# distance -1, so a row shows which of them a call leaves unchanged.
set -euo pipefail
build=$(realpath "${1:?Provide a Chrono build directory configured with the vehicle module}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
inc=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
fb=${3:-${FLATBUFFERS_INCLUDE_DIR:-$root/src/chrono_thirdparty/flatbuffers/include}}
lib=$(dirname "$(find "$build" -name 'libChrono_core.so' -print -quit)")
cat > "$out/reference.cpp" <<'CPP'
#include "chrono_synchrono/flatbuffer/message/SynMessageUtils.cpp"
#include "chrono_synchrono/flatbuffer/message/SynApproachMessage.cpp"
#include "chrono_synchrono/flatbuffer/message/SynMAPMessage.cpp"
#include "chrono_synchrono/flatbuffer/message/SynSPATMessage.cpp"
#include "chrono_synchrono/utils/SynLog.cpp"
#include "chrono_synchrono/controller/SynControllerFunctions.cpp"
#include <iomanip>
#include <iostream>
using namespace chrono;
using namespace chrono::synchrono;

static void put(const ChVector3d& v) { std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z(); }

static ApproachLane lane(double width, ChVector3d a, ChVector3d b) {
    return ApproachLane(width, std::vector<ChVector3d>{a, b});
}

int main() {
    std::cout << std::setprecision(17);
    // DistanceToLine: values below one show which abs overload is compiled.
    const ChVector3d lines[][3] = {
        {{0.3, 0.4, 0}, {0, 0, 0}, {1, 0, 0}},
        {{0.3, -0.4, 7}, {0, 0, -2}, {1, 0, 5}},
        {{2.5, 1.25, 0}, {-1, -1, 0}, {3, 2, 0}},
        {{-3.75, 0.125, 1}, {0.5, 0.5, 0}, {0.5, -4, 0}},
        {{1e-3, 2e-3, 0}, {0, 0, 0}, {1, 1, 0}},
        {{5, 5, 0}, {1, 2, 0}, {1, 2, 3}},  // l1 == l2 in the plane: 0/0
        {{6, 5, 0}, {1, 2, 0}, {1, 2, 0}},
        {{7.25, -3.5, 0}, {100, 200, 0}, {-300, 50, 0}},
    };
    for (auto& c : lines) {
        std::cout << "line";
        put(c[0]), put(c[1]), put(c[2]);
        std::cout << ',' << DistanceToLine(c[0], c[1], c[2]) << '\n';
    }
    // IsInsideBox: strict tests against the segment length and the full width.
    const ChVector3d f(10, 0, 0), b(0, 0, 0);
    const ChVector3d boxes[] = {{5, 0, 0},   {5, 2.9, 0},  {5, 3, 0},    {5, 3.1, 0},  {-0.1, 0, 0}, {10.1, 0, 0},
                                {0, 0, 0},   {10, 0, 0},   {9.5, 0.4, 0}, {0.5, -0.4, 0}, {5, 0, 9.9},  {5, 0, 10},
                                {5, -2.999, 0}, {0.2, 2.9, 0}};
    for (auto& p : boxes) {
        std::cout << "box";
        put(p), put(f), put(b);
        std::cout << ',' << 3. << ',' << IsInsideBox(p, f, b, 3.) << '\n';
    }
    {
        const ChVector3d p(1, 1, 0), g(2, 3, 0), h(-1, -2, 0);
        std::cout << "box";
        put(p), put(g), put(h);
        std::cout << ',' << 0.25 << ',' << IsInsideBox(p, g, h, 0.25) << '\n';
        std::cout << "box";
        put(g), put(g), put(g);
        std::cout << ',' << 1. << ',' << IsInsideBox(g, g, g, 1.) << '\n';
    }
    // Barycentric, including collinear corners (zero denominator).
    const ChVector3d tris[][4] = {
        {{0.25, 0.25, 0}, {0, 0, 0}, {1, 0, 0}, {0, 1, 0}},
        {{2, -1, 0.5}, {0, 0, 0}, {1, 0, 0}, {0, 1, 0}},
        {{0.1, 0.7, 3}, {-1, -1, 1}, {2, -0.5, -1}, {0.5, 3, 2}},
        {{1, 1, 0}, {0, 0, 0}, {1, 1, 0}, {2, 2, 0}},
        {{0, 0, 0}, {0, 0, 0}, {0, 0, 0}, {0, 0, 0}},
    };
    for (auto& t : tris) {
        double u = -5, v = -5, w = -5;
        Barycentric(t[0], t[1], t[2], t[3], u, v, w);
        std::cout << "bary";
        put(t[0]), put(t[1]), put(t[2]), put(t[3]);
        std::cout << ',' << u << ',' << v << ',' << w << '\n';
    }
    // IsInsideQuad: z is dropped, the shared diagonal sp1-cp3 and the edges are outside.
    const ChVector3d q1(0, 0, 0), q2(4, 0, 0), q3(4, 2, 0), q4(0, 2, 0);
    const ChVector3d quads[] = {{1, 0.25, 0}, {3, 1.75, 0}, {2, 1, 0},  {1, 0.5, 0}, {0, 0, 0},    {4, 1, 0},
                                {2, 0, 0},    {5, 1, 0},    {-1, 1, 0}, {1, 1.5, 9}, {3.9, 0.1, -9}, {2, 2.1, 0}};
    for (auto& p : quads) {
        std::cout << "quad";
        put(p), put(q1), put(q2), put(q3), put(q4);
        std::cout << ',' << IsInsideQuad(p, q1, q2, q3, q4) << '\n';
    }
    {
        // Corners in clockwise order and a crossed (bow-tie) quad.
        const ChVector3d p(1, 0.5, 0);
        std::cout << "quad";
        put(p), put(q1), put(q4), put(q3), put(q2);
        std::cout << ',' << IsInsideQuad(p, q1, q4, q3, q2) << '\n';
        std::cout << "quad";
        put(p), put(q1), put(q3), put(q2), put(q4);
        std::cout << ',' << IsInsideQuad(p, q1, q3, q2, q4) << '\n';
    }
    // A MAP: intersection 0 has two approaches, intersection 1 one; lanes overlap
    // so that the first match wins. Intersection 2 is blank up to approach 1.
    auto map = chrono_types::make_shared<SynMAPMessage>();
    map->AddLane(0, 0, lane(2, {10, 0, 0}, {0, 0, 0}));
    map->AddLane(0, 0, lane(2, {10, 3, 0}, {0, 3, 0}));
    map->AddLane(0, 1, lane(1.5, {0, 10, 0}, {0, 20, 0}));
    map->AddLane(1, 0, lane(4, {50, 50, 0}, {60, 60, 0}));
    map->AddLane(1, 0, lane(4, {10, 1.5, 0}, {0, 1.5, 0}));
    map->AddLane(2, 1, lane(1, {-5, -5, 0}, {-5, -15, 0}));
    const ChVector3d queries[] = {{5, 0.5, 0},  {5, 2.5, 0},  {5, 1.5, 0},   {0.5, 15, 0}, {55, 56, 0},
                                  {-5, -10, 0}, {-50, 0, 0},  {5, 1.5, 100}, {1, 3, 0},    {9.9, 0, 0},
                                  {0, 15, 0},   {5.5, 4.9, 0}};
    for (auto& p : queries) {
        for (size_t k = 0; k < map->intersections[0].approaches.size(); ++k) {
            bool inside = false;
            int lane_index = -7;
            double dist = -1;
            UpdateInsideBoxFromApproachMessage(map->intersections[0].approaches[k], p, lane_index, inside, dist);
            std::cout << "approach," << k;
            put(p);
            std::cout << ',' << inside << ',' << lane_index << ',' << dist << '\n';
        }
        bool inside = true;
        int lane_index = -7, approach = -8, intersection = -9;
        double dist = -1;
        UpdateLaneInfoFromMAP(map, p, 0, inside, lane_index, approach, intersection, dist);
        std::cout << "map";
        put(p);
        std::cout << ',' << inside << ',' << lane_index << ',' << approach << ',' << intersection << ',' << dist << '\n';
    }
    // SPAT: SetColor updates every matching lane or appends one.
    auto spat = chrono_types::make_shared<SynSPATMessage>();
    spat->SetColor(0, 0, 0, LaneColor::GREEN);
    spat->SetColor(0, 0, 1, LaneColor::YELLOW);
    spat->SetColor(0, 1, 0, LaneColor::RED);
    spat->SetColor(1, 0, 1, LaneColor::GREEN);
    spat->SetColor(0, 0, 1, LaneColor::GREEN);
    spat->lanes.push_back({2, 2, 2, LaneColor::YELLOW});
    spat->lanes.push_back({2, 2, 2, LaneColor::GREEN});
    const int lanes[][3] = {{0, 0, 0}, {0, 0, 1}, {0, 1, 0}, {1, 0, 1}, {2, 2, 2}, {1, 0, 0}, {-1, 0, 0}, {0, 0, 2}};
    for (auto& l : lanes) {
        auto color = GetLaneColorFromMessage(spat, l[0], l[1], l[2]);
        std::cout << "spat," << l[0] << ',' << l[1] << ',' << l[2] << ',' << static_cast<int>(color) << '\n';
    }
}
CPP
cd "$out"
"${CXX:-$compiler}" -std=c++20 -DFLATBUFFERS_USE_STD_SPAN=1 -O0 -g0 -DNDEBUG \
    -DEIGEN_DONT_PARALLELIZE -DSYN_API_COMPILE \
    -I"$root/src" -I"$build" -isystem "$inc" -isystem "$fb" \
    -isystem "$root/src/chrono_thirdparty/yaml-cpp/include" reference.cpp \
    -L"$lib" -Wl,-rpath,"$lib" -lChrono_core -o reference
# SynLog writes the not-found notice of GetLaneColorFromMessage to stdout.
./reference | grep -v '^Passed intersection/approach/lane' > synchrono-controller.csv
