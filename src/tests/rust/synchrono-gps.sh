#!/usr/bin/env bash
# Usage: bash synchrono-gps.sh BUILD OUT
# Use the configured Chrono headers and Eigen. Compile the route implementations
# directly so the checks run with and without assertions, without MPI or networking.
# synchrono-gps.csv, headerless:
#   point,lat,lon,alt,height,x,y,z
#   curve,case,knot,point xyz,in control xyz,out control xyz  (case: see main)
#   count,case,knots,closed
#   crossing,origin_lat,origin_lon,longitude,x
#   radians,lat,lon,lat_rad,lon_rad  (GPScoord::lat_rad and lon_rad of each point)
set -euo pipefail
build=$(realpath "${1:?Provide a Chrono build directory configured with the vehicle module}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(realpath "$(dirname "$0")/../../..")
compiler=$(setting CMAKE_CXX_COMPILER)
inc=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/reference.cpp" <<'CPP'
#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>
#include <stdexcept>
#include <vector>
#define private public
#include "chrono/core/ChBezierCurve.h"
#undef private
#include "chrono_synchrono/utils/SynGPSTools.h"
using namespace chrono;
using namespace chrono::synchrono;

struct Slope : public vehicle::ChTerrain {
    mutable ChVector3d last;
    mutable int queries = 0;
    double GetHeight(const ChVector3d& p) const override {
        last = p;
        ++queries;
        return 0.5 + 0.01 * p.x() - 0.02 * p.y() + 1e-9 * p.z();
    }
};

static std::ofstream csv("synchrono-gps.csv");

static void check(bool ok, const std::string& message) {
    if (!ok)
        throw std::runtime_error(message);
}

template <class F>
static void rejects(F load, const std::string& context) {
    try {
        load();
    } catch (const std::invalid_argument& e) {
        check(std::string(e.what()).find(context) != std::string::npos, e.what());
        return;
    }
    throw std::runtime_error("accepted invalid route " + context);
}

static void same(const ChBezierCurve& a, const ChBezierCurve& b) {
    check(a.IsClosed() == b.IsClosed() && a.GetNumPoints() == b.GetNumPoints(), "curve shape");
    for (size_t i = 0; i < a.GetNumPoints(); ++i) {
        check((a.GetPoint(i) - b.GetPoint(i)).Length() < 1e-12, "knot");
        check((a.m_inCV[i] - b.m_inCV[i]).Length() < 1e-12, "incoming handle");
        check((a.m_outCV[i] - b.m_outCV[i]).Length() < 1e-12, "outgoing handle");
    }
}

static void curve(int c, const std::shared_ptr<ChBezierCurve>& b) {
    check(b->IsClosed() == (c != 0), "closure flag");
    if (b->IsClosed() && c != 6) {
        auto last = b->GetNumSegments() - 1;
        check((b->EvalDer(0, 0) - b->EvalDer(last, 1)).Length() < 1e-10, "spline seam derivative");
        check((b->GetPoint(last) - b->GetPoint(last + 1)).Length() > 0, "duplicate terminal knot");
    }
    csv << "count," << c << ',' << b->GetNumPoints() << ',' << b->IsClosed() << '\n';
    for (size_t i = 0; i < b->GetNumPoints(); ++i) {
        csv << "curve," << c << ',' << i;
        for (auto* v : {&b->m_points[i], &b->m_inCV[i], &b->m_outCV[i]})
            csv << ',' << v->x() << ',' << v->y() << ',' << v->z();
        csv << '\n';
    }
}

int main() {
    csv << std::setprecision(17);
    auto terrain = std::make_shared<Slope>();
    SynGPSTools tools(GPScoord(43.0731, -89.4012, 260), terrain);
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
    // Cases 0 and 1 use the same knots. Case 2 has a 4.45 cm gap.
    // Case 3 differs only in altitude, which does not change the projected position.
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
    const std::string polygon = "3 9\n0 0 0 -1 0 0 1 0 0\n10 5 1 9 5 1 11 5 1\n20 0 2 19 0 2 21 0 2";
    std::ofstream("gps9.txt") << polygon;
    curve(6, tools.CurveFromGPS("gps9.txt", 1, true));

    // Match the vector and text overloads on either side of the 1 mm threshold.
    for (double gap : {0., 8e-9, 1e-8, 4e-7}) {
        auto points = path;
        points.emplace_back(43.0731 + gap, -89.4012, 5);
        std::ofstream text("gap.txt");
        text << std::setprecision(17) << "5 2\n";
        for (auto& point : points)
            text << point.lat() << ' ' << point.lon() << '\n';
        text.close();
        auto file = tools.CurveFromGPS("gap.txt", 0, true);
        same(*file, *tools.CurveFromGPS(points, 0, true));
        check(file->GetNumPoints() == (gap < 1e-8 ? 5 : 6), "metric closure");
        if (gap == 4e-7)
            curve(7, file);
    }

    const std::string pair = "3 2\n43 -89\n43.01 -89\n43.02 -89.01";
    const std::string triple = "3 3\n0 0 0\n10 5 1\n20 0 2";
    SynGPSTools cartesian(GPScoord(0, 0), nullptr);
    rejects([&] { cartesian.To3DCartesian(GPScoord(0, 0)); }, "terrain");
    for (bool closed : {false, true}) {
        for (auto& input : {pair, triple, polygon}) {
            std::ofstream("last.txt") << input;
            auto a = tools.CurveFromGPS("last.txt", 0, closed);
            check(a->IsClosed() == closed, "requested closure");
            if (input != pair) {
                same(*a, *ChBezierCurve::Read("last.txt", closed));
                same(*a, *cartesian.CurveFromGPS("last.txt", 0, closed));
            }
            if (input == triple && closed) {
                a->Write("closed.txt");
                auto copy = ChBezierCurve::Read("closed.txt", true);
                check(copy->IsClosed() && a->GetNumPoints() == copy->GetNumPoints(), "closed round trip");
                for (size_t i = 0; i < a->GetNumPoints(); ++i) {
                    check((a->GetPoint(i) - copy->GetPoint(i)).Length() < 1e-4, "stored knot");
                    check((a->m_inCV[i] - copy->m_inCV[i]).Length() < 1e-4, "stored incoming handle");
                    check((a->m_outCV[i] - copy->m_outCV[i]).Length() < 1e-4, "stored outgoing handle");
                }
            }
            std::ofstream("last.txt") << input << '\n';
            same(*a, *tools.CurveFromGPS("last.txt", 0, closed));
        }
        for (int n : {0, 1}) {
            std::vector<GPScoord> tiny(n, GPScoord(43, -89));
            rejects([&] { tools.CurveFromGPS(tiny, 0, closed); }, "waypoints");
            std::ofstream("tiny.txt") << n << " 2\n" << (n ? "43 -89\n" : "");
            rejects([&] { tools.CurveFromGPS("tiny.txt", 0, closed); }, "tiny.txt");
        }
    }
    for (auto input : {"3 3\n0 0 0\n\n1 0 0\n2 0 0", "3", "-1 2", "3+2", "2 2\n43-89\n43 -89", "3 2\n43 -89\n43.01\n43 -89", "3 2\n43 -89\n43.01 x\n43 -89",
                       "2 2\n43 -89", "2 2\n43 -89\n43 1abc", "2 2\n43 -89\n43 inf", "2 3\n0 0 0\n1 1",
                       "2 9\n0 0 0 0 0 0 0 0 0\n1 1 1 1 1 1 1 1"}) {
        std::ofstream("bad.txt") << input;
        int before = terrain->queries;
        rejects([&] { tools.CurveFromGPS("bad.txt"); }, "bad.txt");
        check(terrain->queries == before, "projection before validation");
    }
    std::vector<GPScoord> line(path.begin(), path.begin() + 2);
    rejects([&] { tools.CurveFromGPS(line, 0, true); }, "waypoints");
    check(tools.CurveFromGPS(line)->GetNumSegments() == 1, "open line after rejection");

    for (double lat : {0., 60.}) {
        for (double sign : {-1., 1.}) {
            double origin = sign * 179.999;
            SynGPSTools crossing(GPScoord(lat, origin), terrain);
            auto p = crossing.To3DCartesian(GPScoord(lat, -origin));
            auto expected = sign * EARTH_RADIUS * 0.002 * CH_DEG_TO_RAD * std::cos(lat * CH_DEG_TO_RAD);
            check(std::abs(p.x() - expected) < 1e-5 && p.y() == 0 && terrain->last.x() == p.x(), "short arc");
            csv << "crossing," << lat << ',' << origin << ',' << -origin << ',' << p.x() << '\n';
            std::vector<GPScoord> route = {{lat, origin}, {lat, -origin}};
            check(crossing.CurveFromGPS(route)->GetPoint(1).x() == p.x(), "crossing route");
        }
    }
    SynGPSTools edge(GPScoord(0, 180), terrain);
    check(edge.To3DCartesian(GPScoord(0, -180)).x() == 0, "same meridian");
    SynGPSTools zero(GPScoord(0, 0), terrain);
    for (double lon : {-180., 180.})
        check(zero.To3DCartesian(GPScoord(0, lon)).x() * lon > 0, "half-turn sign");
    for (double origin : {-172., 8.}) {
        SynGPSTools half(GPScoord(0, origin), terrain);
        auto x = half.To3DCartesian(GPScoord(0, origin < 0 ? 8. : -172.)).x();
        check(x * origin < 0 && terrain->last.x() == x, "offset half-turn sign");
    }
    csv.close();
    check(csv.good(), "write reference");
}
CPP
cd "$out"
for mode in debug release; do
    flags=()
    if [[ $mode == release ]]; then flags+=(-DNDEBUG -O2); fi
    # Rust rounds degrees to radians before subtracting the origin. Fusing
    # just one conversion with the subtraction shifts even the origin itself.
    "${CXX:-$compiler}" -std=c++17 -ffp-contract=off -g0 -ffunction-sections -fdata-sections -Wl,--gc-sections "${flags[@]}" \
        -I"$root/src" -I"$build" -isystem "$inc" -isystem "$root/src/chrono_thirdparty/yaml-cpp/include" \
        "$root/src/chrono/core/ChBezierCurve.cpp" "$root/src/chrono_synchrono/utils/SynGPSTools.cpp" \
        "$root/src/chrono_vehicle/ChTerrain.cpp" "$root/src/chrono_vehicle/ChWorldFrame.cpp" reference.cpp -o reference
    ./reference
    echo "SynChrono GPS $mode passed"
done
