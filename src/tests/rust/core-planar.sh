#!/usr/bin/env bash
# bash core-planar.sh BUILD OUT (shared Chrono_core)
# Vector rows contain a, b, scalar and the ChVector2d operations below.
# Hull rows contain n, input pairs, perimeter, area, hull size and output pairs.
# Rows of planar-hull-methods.csv start with the method (0 JARVIS, 1 GRAHAM): one to four points,
# points on one line and repeated points.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/planar.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/utils/ChConvexHull.h"
#include <cmath>
#include <fstream>
#include <iomanip>
#include <stdexcept>
using namespace chrono;

void pair(std::ostream& stream, ChVector2d v) {
    stream << ',' << v.x() << ',' << v.y();
}
int main() {
    std::ofstream vectors("core-planar.csv"), hulls("planar-hull.csv"), methods("planar-hull-methods.csv");
    vectors << std::setprecision(17);
    hulls << std::setprecision(17);
    for (ChVector2d a : std::vector<ChVector2d>{{0,0},{1,0},{0,-1},{1,1},{-2,2},{3,-4},{1e-200,0},{-.25,6.5}}) {
        for (ChVector2d b : std::vector<ChVector2d>{{1,1},{-2,2},{2.25,-.5}}) {
            for (double s : {-1.5,.125,1.0}) {
                vectors << a.x() << ',' << a.y();
                pair(vectors,b);
                vectors << ',' << s;
                for (auto v : {a+b,a-b,a*b,a/b,-a,a*s,a/s}) pair(vectors,v);
                vectors << ',' << a.Dot(b) << ',' << a.Length() << ',' << a.Length2() << ',' << a.LengthInf();
                auto unit = a;
                vectors << ',' << unit.Normalize();
                pair(vectors,unit);
                pair(vectors,a.GetOrthogonalVector());
                auto resized = a;
                resized.SetLength(s);
                pair(vectors,resized);
                auto rotated = a;
                rotated.Rotate(s);
                pair(vectors,rotated);
                auto magnitude = a;
                magnitude.Abs();
                pair(vectors,magnitude);
                vectors << ',' << a.GetMaxComponent() << ',' << a.IsNull() << ',' << a.Equals(b)
                        << ',' << a.Equals(b,std::abs(s)) << ',' << (a<b) << ',' << (a<=b)
                        << ',' << (a>b) << ',' << (a>=b) << '\n';
            }
        }
    }

    auto check = [&](std::vector<ChVector2d> points) {
        utils::ChConvexHull2D hull(points);
        if (hull.GetHull().empty() || hull.GetHull().size() > points.size()+1)
            throw std::runtime_error("incomplete Jarvis traversal");
        hulls << points.size();
        for (auto p : points) pair(hulls,p);
        hulls << ',' << hull.GetPerimeter() << ',' << hull.GetArea() << ',' << hull.GetHull().size();
        for (auto p : hull.GetHull()) pair(hulls,p);
        hulls << '\n';
    };
    methods << std::setprecision(17);
    for (auto method : {utils::ChConvexHull2D::JARVIS, utils::ChConvexHull2D::GRAHAM}) {
        for (std::vector<ChVector2d> points : std::vector<std::vector<ChVector2d>>{
                 {{-1, 2}},
                 {{3, 4}, {0, 0}},
                 {{0, 1}, {1, 0}, {0, 0}},
                 {{0, 0}, {1, 0}, {1, 1}, {0, 1}},
                 {{0, 0}, {1, 0}, {2, 0}, {3, 0}},
                 {{2, 2}, {0, 0}, {1, 1}, {0, 0}, {3, 3}},
                 {{0, 0}, {0, 0}, {1, 0}, {1, 1}, {0, 1}, {1, 1}},
                 {{0, 0}, {1, 0}, {2, 0}, {2, 2}, {0, 2}, {1, 2}, {1, 1}},
                 {{4, 5}, {4, 5}, {4, 5}, {4, 5}}}) {
            methods << method << ',' << points.size();
            for (auto p : points) pair(methods, p);
            utils::ChConvexHull2D hull(points, method);
            methods << ',' << hull.GetPerimeter() << ',' << hull.GetArea() << ',' << hull.GetHull().size();
            for (auto p : hull.GetHull()) pair(methods, p);
            methods << '\n';
        }
    }
    check({{-1,2}});
    check({{3,4},{0,0}});
    check({{0,1},{1,0},{0,0}});
    check({{4,1},{4,5},{0,5},{0,1},{3,1},{1,1},{4,4},{1,4}});
    check({{0,0},{1,0},{2,0},{3,0},{4,0}});
    for (int k = 0; k < 48; ++k) {
        std::vector<ChVector2d> points;
        for (int j = 0; j < 4+k; ++j) {
            auto t = j * .75 + k * .31;
            points.emplace_back(std::sin(t) * (j%5+1) - .25*k,
                                std::cos(t) * (j%7+1) + .125*k);
        }
        check(points);
    }
    return vectors.flush() && hulls.flush() ? 0 : 1;
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
(cd "$out" && "$tmp/reference")
