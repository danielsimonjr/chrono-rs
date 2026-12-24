#!/usr/bin/env bash
# Usage: bash nurbs-projection.sh BUILD OUT (shared Chrono_core)
# OUT/cpp.csv rows: curve, t, second derivative xyz, curvature, target xyz,
# tolerance, nearest t, converged, nearest xyz, distance, curvature at nearest.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/nurbs-projection.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/projection.cpp" <<'CPP'
#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include "chrono/geometry/ChLineNurbs.h"

using namespace chrono;

// ChLineNurbs exposes GetTangent but no curvature method. Use the second
// derivatives of Chrono's rational basis in the same knot coordinates.
ChVector3d second(ChLineNurbs& c, double t) {
    const int p = c.GetOrder();
    const double u = c.ComputeKnotUfromU(t);
    const int first = ChBasisToolsBSpline::FindSpan(p, u, c.Knots()) - p;
    ChVectorDynamic<> r(p + 1), dr(p + 1), ddr(p + 1);
    ChBasisToolsNurbs::BasisEvaluateDeriv(p, u, c.Weights(), c.Knots(), r, dr, ddr);
    ChVector3d result = VNULL;
    for (int i = 0; i <= p; ++i)
        result += c.Points()[first + i] * ddr(i);
    return result;
}

double curvature(ChLineNurbs& c, double t) {
    const auto v = c.GetTangent(t);
    const double k = Vcross(v, second(c, t)).Length() / std::pow(v.Length(), 3);
    if (!std::isfinite(k))
        throw std::runtime_error("Undefined curvature in regular sample");
    return k;
}

void sample(int id, ChLineNurbs& c, double join) {
    for (double t : {0., .0625, .25, join - .03125, join - 1.e-7, join,
                     join + 1.e-7, join + .03125, .75, .9375, 1.}) {
        const auto a = second(c, t);
        // Offset targets along the first span's normal or the circle's axis.
        const auto shift = id == 0 ? ChVector3d(.03125, 0, 0) : ChVector3d(0, 0, .0625);
        const auto point = c.Evaluate(t) + shift;
        for (double tol : {0., .005}) {
            double u = 0;
            const bool converged = c.FindNearestLinePoint(point, u, .25, tol);
            const auto p = c.Evaluate(u);
            std::cout << id << ',' << t << ',' << a.x() << ',' << a.y() << ',' << a.z()
                      << ',' << curvature(c, t) << ',' << point.x() << ',' << point.y()
                      << ',' << point.z() << ',' << tol << ',' << u << ',' << converged
                      << ',' << p.x() << ',' << p.y() << ',' << p.z()
                      << ',' << (p - point).Length() << ',' << curvature(c, u) << '\n';
        }
    }
}

int main() {
    std::cout << std::setprecision(17);
    // Retain demo_VSG_assets.cpp's cubic exactly on [-2,1]. Match its end
    // derivative with the first handle and weight of a spatial span [1,6].
    ChVectorDynamic<> knots(11), weights(7);
    knots << -2., -2., -2., -2., 1., 1., 1., 6., 6., 6., 6.;
    weights << 1., 1., 1., 1., 5./3., .625, 1.25;
    ChLineNurbs cubic(3, {{1,2,-1}, {1,3,-1}, {1,3,-2}, {1,4,-2},
                          {1,5,-2}, {2,5,-1}, {3,5,-2}}, &knots, &weights);
    sample(0, cubic, .375);

    ChVectorDynamic<> circle_knots(8), circle_weights(5);
    circle_knots << 0., 0., 0., .5, .5, 1., 1., 1.;
    circle_weights << 1., std::sqrt(.5), 1., std::sqrt(.5), 1.;
    ChLineNurbs circle(2, {{1,0,0}, {1,1,0}, {0,1,0}, {-1,1,0}, {-1,0,0}},
                       &circle_knots, &circle_weights);
    sample(1, circle, .5);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/projection.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/projection"
"$tmp/projection" > "$out/cpp.csv"
