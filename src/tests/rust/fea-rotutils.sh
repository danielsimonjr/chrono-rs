#!/usr/bin/env bash
# Usage: bash src/tests/rust/fea-rotutils.sh BUILD OUT (shared Chrono_core)
# The finite-rotation functions of chrono::fea::rotutils (ChRotUtils.h) at rotation vectors of 25 lengths in 5
# directions: zero, tiny, on both sides of each series threshold (1.1, 1.3, 1.5, 1.6, 1.7, 1.8), at pi/2 where
# VecRot changes branch, near and at pi, and beyond pi and 2 pi.
# Headerless OUT/fea-rotutils.csv, 106 columns per row:
#   row index, phi xyz,
#   RotCo with cid 1 to 6 (1 + 2 + ... + 6 = 21 values), CoeffCStar (1), CoeffEStar (2),
#   Rot, DRot, RotAndDRot (Phi then Ga), DRot_IT, DRot_I (9 values each, row-major),
#   VecRot(Rot(phi)), Elle(phi, a) with a = (0.3, -0.7, 1.1), row-major, then the matrix of the quaternion
#   QuatFromAngleAxis(|phi|, direction) and its VecRot, which takes the other branch of VecRot near pi.
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/fea-rotutils.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/rotutils.cpp" <<'CPP'
#include <cmath>
#include <iomanip>
#include <iostream>
#include <vector>
// ChRotUtils.h does not include the header of ChStarMatrix33 that it uses.
#include "chrono/core/ChMatrixMBD.h"
#include "chrono/core/ChRotation.h"
#include "chrono/fea/ChRotUtils.h"

using namespace chrono;
using namespace chrono::fea::rotutils;

void Put(const ChMatrix33<>& m) {
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
            std::cout << ',' << m(i, j);
}

int main() {
    std::cout << std::setprecision(17);
    std::vector<double> lengths{0,      1e-9,   1e-3,   0.5,    1.0999, 1.1001, 1.2999, 1.3001, 1.4999,
                                1.5001, 1.5999, 1.6001, 1.6999, 1.7001, 1.7999, 1.8001, 2.5,    CH_PI_2,
                                CH_PI_2 + 1e-9, 3.0, CH_PI - 1e-7, CH_PI, 4.0, 6.0, 7.5};
    std::vector<ChVector3d> directions{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}, {1, 2, 3}, {-0.3, 0.8, -0.5}};
    const ChVector3d a(0.3, -0.7, 1.1);
    int row = 0;
    for (auto d : directions) {
        d.Normalize();
        for (double l : lengths) {
            ChVector3d phi = d * l;
            std::cout << row++ << ',' << phi.x() << ',' << phi.y() << ',' << phi.z();
            for (int cid = 1; cid <= 6; cid++) {
                double cf[6];
                RotCo(cid, phi, phi, cf);
                for (int k = 0; k < cid; k++)
                    std::cout << ',' << cf[k];
            }
            double coeff[6], stars[2];
            CoeffCStar(phi, phi, coeff, stars);
            std::cout << ',' << stars[0];
            CoeffEStar(phi, phi, coeff, stars);
            std::cout << ',' << stars[0] << ',' << stars[1];
            Put(Rot(phi));
            Put(DRot(phi));
            ChMatrix33<> p, g;
            RotAndDRot(phi, p, g);
            Put(p);
            Put(g);
            Put(DRot_IT(phi));
            Put(DRot_I(phi));
            ChVector3d back = VecRot(Rot(phi));
            std::cout << ',' << back.x() << ',' << back.y() << ',' << back.z();
            Put(Elle(phi, a));
            ChMatrix33<> fromq_matrix(QuatFromAngleAxis(l, d));
            Put(fromq_matrix);
            ChVector3d fromq = VecRot(fromq_matrix);
            std::cout << ',' << fromq.x() << ',' << fromq.y() << ',' << fromq.z();
            std::cout << '\n';
        }
    }
}
CPP
"$compiler" -std=c++17 -O2 -I"$root/src" -I"$build" -I"$eigen" ${CPATH:+-I"$CPATH"} "$tmp/rotutils.cpp" \
    -L"$build/lib" -lChrono_core -Wl,-rpath,"$build/lib" -o "$tmp/rotutils"
"$tmp/rotutils" > "$out/fea-rotutils.csv"
