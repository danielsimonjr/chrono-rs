#!/usr/bin/env bash
# Usage: bash synchrono-gps.sh BUILD OUT [FLATBUFFERS_INCLUDE_DIR]
# The real SynGPSTools (To3DCartesian and both CurveFromGPS overloads) on a sloped
# ChTerrain defined here, with the real ChBezierCurve. Build requirements as in
# synchrono-zombies.sh; the vehicle library is not linked (ChTerrain methods other
# than the overridden GetHeight are never called).
# synchrono-gps.csv, headerless:
#   point,lat,lon,alt,height,x,y,z
#   curve,case,knot,point xyz,in control xyz,out control xyz  (case: see main)
#   count,case,knots
#   radians,lat,lon,lat_rad,lon_rad  (GPScoord::lat_rad and lon_rad of each point)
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
#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>
#include <vector>
#define private public
#include "chrono/core/ChBezierCurve.h"
#undef private
#include "chrono_synchrono/utils/SynLog.cpp"
#include "chrono_synchrono/utils/SynGPSTools.cpp"
using namespace chrono;
using namespace chrono::synchrono;

struct Slope : public vehicle::ChTerrain {
    double GetHeight(const ChVector3d& p) const override { return 0.5 + 0.01 * p.x() - 0.02 * p.y() + 1e-9 * p.z(); }
};

static std::ofstream csv("synchrono-gps.csv");

static void curve(int c, const std::shared_ptr<ChBezierCurve>& b) {
    csv << "count," << c << ',' << b->GetNumPoints() << '\n';
    for (size_t i = 0; i < b->GetNumPoints(); ++i) {
        csv << "curve," << c << ',' << i;
        for (auto* v : {&b->m_points[i], &b->m_inCV[i], &b->m_outCV[i]})
            csv << ',' << v->x() << ',' << v->y() << ',' << v->z();
        csv << '\n';
    }
}

int main() {
    csv << std::setprecision(17);
    SynGPSTools tools(GPScoord(43.0731, -89.4012, 260), chrono_types::make_shared<Slope>());
    const double pts[][4] = {{43.0731, -89.4012, 0, 0.5}, {43.0741, -89.4012, 0, 0},     {43.0731, -89.4, 0, 1.25},
                             {43.06, -89.42, 17, -2},     {-12.5, 130.25, 0, 0.5},       {43.0731, 90.5988, 0, 0.5},
                             {89.9, -89.4012, 0, 0.5},    {43.07312345, -89.40123456, 3, 0.5}};
    for (auto& p : pts) {
        auto v = tools.To3DCartesian(GPScoord(p[0], p[1], p[2]), p[3]);
        csv << "point," << p[0] << ',' << p[1] << ',' << p[2] << ',' << p[3] << ',' << v.x() << ',' << v.y() << ','
            << v.z() << '\n';
    }
    for (auto& p : pts) {
        GPScoord g(p[0], p[1], p[2]);
        csv << "radians," << p[0] << ',' << p[1] << ',' << g.lat_rad() << ',' << g.lon_rad() << '\n';
    }
    // Case 0: open path; 1: closed (the first point is appended); 2: already closed
    // within 1e-6 degrees; 3: closed whose ends differ only in altitude (degrees and
    // metres are mixed in the closure test).
    std::vector<GPScoord> path = {{43.0731, -89.4012}, {43.0736, -89.4005}, {43.0742, -89.4011}, {43.0738, -89.4020}};
    curve(0, tools.CurveFromGPS(path, 0.25, false));
    curve(1, tools.CurveFromGPS(path, 0.25, true));
    auto loop = path;
    loop.push_back(GPScoord(43.0731 + 4e-7, -89.4012));
    curve(2, tools.CurveFromGPS(loop, 0, true));
    auto lifted = path;
    lifted.push_back(GPScoord(43.0731, -89.4012, 5));
    curve(3, tools.CurveFromGPS(lifted, 0, true));
    // Case 4: a two-column file, closed (Cartesian closure test). Case 5: a
    // three-column file, read as a Bezier curve.
    {
        std::ofstream f("gps2.txt");
        f << std::setprecision(17) << "4 2\n";
        for (auto& g : path)
            f << g.lat() << ' ' << g.lon() << '\n';
    }
    curve(4, tools.CurveFromGPS("gps2.txt", 1, true));
    {
        std::ofstream f("gps3.txt");
        f << "3 3\n0 0 0\n10 5 1\n20 0 2\n";
    }
    curve(5, tools.CurveFromGPS("gps3.txt", 1, true));
    return 0;
}
CPP
cd "$out"
"${CXX:-$compiler}" -std=c++20 -DFLATBUFFERS_USE_STD_SPAN=1 -O0 -g0 -DNDEBUG \
    -DEIGEN_DONT_PARALLELIZE -DSYN_API_COMPILE -DCHRONO_DATA="\"$root/data\"" \
    -I"$root/src" -I"$build" -isystem "$inc" -isystem "$fb" \
    -isystem "$root/src/chrono_thirdparty/yaml-cpp/include" reference.cpp \
        -L"$lib" -Wl,-rpath,"$lib" -lChrono_core -Wl,--unresolved-symbols=ignore-all -o reference
./reference | grep -v 'File specified actually describes' || true
