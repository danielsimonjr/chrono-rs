#!/usr/bin/env bash
# Usage: bash core-basis3.sh BUILD OUT (shared Chrono_core)
# OUT/cpp.csv: axis,default_hint,direction XYZ,hint XYZ,axes XYZ each,quaternion WXYZ,A*v,A^T*v,valid.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/basis.cpp" <<'CPP'
#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include "chrono/core/ChMatrix33.h"

using namespace chrono;

struct Input {
    ChVector3d direction;
    ChVector3d hint;
    bool use_default = false;
};

void triple(const ChVector3d& v) {
    if (!std::isfinite(v.x()) || !std::isfinite(v.y()) || !std::isfinite(v.z()))
        throw std::runtime_error("Non-finite basis row");
    std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
}

int main() {
    std::cout << std::setprecision(17);
    const ChVector3d v(.25, -2, 1.5);
    const Input cases[] = {
        {{2, -3, 5}, VNULL, true}, {VECT_X, VNULL, true}, {VECT_Y, VNULL, true},
        {VECT_Z, VNULL, true}, {VNULL, VNULL, true}, {{-1, -2, -3}, {4, -5, 6}},
        {VNULL, {2, 1, 3}}, {VECT_X, VECT_X}, {-VECT_Y, VECT_Y}, {VECT_Z, VNULL},
        {{1, 2, 3}, {-2, -4, -6}}, {{1, 1, 1}, {1e30, 1e30, 1e30}},
        // A nonzero normal, however small, is used if its squared norm survives.
        {VECT_X, {1, 0, 1e-150}}, {VECT_X, {1, 0, 1e-200}}, {{1e-200, 0, 0}, VNULL, true},
        {{-3, 4, 0}, {0, 0, 2}}, {{0, -1, 0}, {-1, 0, 0}}, {{-1, 0, 0}, {0, 0, -1}},
        // Severe cancellation requires a new transverse direction.
        {{1, 2, 3}, {1, 2 + 1e-14, 3}},
    };
    for (int axis = 0; axis < 3; ++axis) {
        for (const auto& test : cases) {
            const auto& d = test.direction;
            const auto& h = test.hint;
            ChMatrix33<> a;
            ChVector3d x, y, z;
            switch (axis) {
                case 0:
                    if (test.use_default) a.SetFromAxisX(d); else a.SetFromAxisX(d, h);
                    d.GetDirectionAxesAsX(x, y, z, test.use_default ? VECT_Y : h);
                    break;
                case 1:
                    if (test.use_default) a.SetFromAxisY(d); else a.SetFromAxisY(d, h);
                    d.GetDirectionAxesAsY(x, y, z, test.use_default ? VECT_Z : h);
                    break;
                default:
                    if (test.use_default) a.SetFromAxisZ(d); else a.SetFromAxisZ(d, h);
                    d.GetDirectionAxesAsZ(x, y, z, test.use_default ? VECT_X : h);
            }
            if (x != a.GetAxisX() || y != a.GetAxisY() || z != a.GetAxisZ())
                throw std::runtime_error("ChMatrix33 and ChVector3 disagree");
            const auto q = a.GetQuaternion();
            if (!std::isfinite(q.Length()))
                throw std::runtime_error("Non-finite quaternion");
            const bool valid = std::abs(x.Dot(y)) <= 1e-12 && std::abs(y.Dot(z)) <= 1e-12 &&
                               std::abs(z.Dot(x)) <= 1e-12 && std::abs(x.Length2() - 1) <= 1e-12 &&
                               std::abs(y.Length2() - 1) <= 1e-12 && std::abs(z.Length2() - 1) <= 1e-12;
            const auto& primary = axis == 0 ? x : (axis == 1 ? y : z);
            if (!valid || (d.Length() > 0 && (primary - d.GetNormalized()).Length() > 1e-12))
                throw std::runtime_error("invalid rotation or misaligned primary column");
            std::cout << axis << ',' << test.use_default;
            for (const auto& p : {d, h, x, y, z})
                triple(p);
            std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
            triple(a * v);
            triple(a.transpose() * v);
            std::cout << ',' << valid << '\n';
        }
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/basis.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/basis"
"$out/basis" > "$out/cpp.csv"
