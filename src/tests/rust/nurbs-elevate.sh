#!/usr/bin/env bash
# Usage: bash nurbs-elevate.sh BUILD OUT (shared Chrono_core)
# OUT/cpp.csv rows: curve, normalized t, position xyz,
# dP/du xyz and d²P/du² xyz in original knot coordinates.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/nurbs-elevate.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/elevate.cpp" <<'CPP'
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

// Chrono supplies the source evaluation, including the one-sided derivatives
// at the interior break. Degree elevation and removal are performed in Rust.
void sample(int id, ChLineNurbs c) {
    for (double t : {0., .0625, .125, .25-1e-7, .25, .25+1e-7, .375,
                     .5-1e-7, .5, .5+1e-7, .625, .75, .875, .9375, 1.}) {
        std::cout << id << ',' << t;
        for (auto v : {c.Evaluate(t), c.GetTangent(t), second(c,t)}) {
            if (!std::isfinite(v.Length()))
                throw std::runtime_error("Non-finite reference");
            std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
        }
        std::cout << '\n';
    }
}

int main() {
    std::cout << std::setprecision(17);
    // Two exact quarter circles with unequal knot widths and different
    // tangent magnitudes at the join, despite their common tangent line.
    ChVectorDynamic<> arc(8), circle(5);
    arc << -2.,-2.,-2.,0.,0.,6.,6.,6.;
    circle << 1.,std::sqrt(.5),1.,std::sqrt(.5),1.;
    sample(0, ChLineNurbs(2, {{1,0,0},{1,1,0},{0,1,0},{-1,1,0},{-1,0,0}}, &arc, &circle));

    ChVectorDynamic<> cubic(10), weights(6);
    cubic << -2.,-2.,-2.,-2.,0.,2.,6.,6.,6.,6.;
    weights << 1.,2.,.75,1.5,.5,1.;
    sample(1, ChLineNurbs(3, {{0,0,0},{1,1,0},{1,2,1},{2,1,3},{4,2,-1},{5,0,1}}, &cubic, &weights));

    // Weighted quadratic with one redundant knot at u=0, normalized t=.25.
    ChVectorDynamic<> inserted(7), w(4);
    inserted << -2.,-2.,-2.,0.,6.,6.,6.;
    w << 1.,1.25,1.75,1.;
    sample(2, ChLineNurbs(2, {{0,0,0},{.4,.8,0},{8./7,12./7,2./7},{2,0,2}}, &inserted, &w));
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/elevate.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/elevate"
"$tmp/elevate" > "$out/cpp.csv"
