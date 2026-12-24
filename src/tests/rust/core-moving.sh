#!/usr/bin/env bash
# Usage: bash core-moving.sh BUILD OUT
# cpp.csv: case, operation, two input frames and result (19 each), q' and q'',
# local angular velocity/acceleration, R' and R'' row-major, then point tests
# using B's origin, velocity and acceleration with the resulting frame.
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/core-moving.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include "chrono/core/ChFrameMoving.h"

using namespace chrono;
using Motion = ChFrameMoving<>;
using Pose = ChFrame<>;

void Check(bool test) {
    if (!test) throw std::runtime_error("inconsistent ChFrameMoving overloads");
}

void Print(ChVector3d v) {
    std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
}
void Print(ChQuaterniond q) {
    std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
}
void Print(const ChMatrix33<>& m) {
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j) std::cout << ',' << m(i, j);
}
void Print(const Motion& f) {
    Print(f.GetPos());
    Print(f.GetRot());
    Print(f.GetLinVel());
    Print(f.GetAngVelParent());
    Print(f.GetLinAcc());
    Print(f.GetAngAccParent());
}

Motion Make(ChVector3d p, ChQuaterniond q, bool local) {
    Motion f(p, q.GetNormalized());
    f.SetPosDt({.5, 1., -.375});
    f.SetPosDt2({-1., -.875, 4.});
    if (local) {
        f.SetLinVel({-.5, .25, 1.75});
        f.SetLinAcc({.125, -.5, -2.});
        f.SetAngVelLocal({1.75, -2., .125});
        f.SetAngAccLocal({-.5, .375, 1.25});
    } else {
        f.SetAngVelParent({-.25, 4., -3.});
        f.SetAngAccParent({1.25, -.125, .5});
    }
    return f;
}

void Case(int i, Motion a, Motion b) {
    int op = 0;
    auto p = b.GetPos();
    auto v = b.GetPosDt();
    auto acc = b.GetPosDt2();
    auto trace = [&](Motion f) {
        std::cout << i << ',' << op++;
        Print(a);
        Print(b);
        Print(f);
        Print(f.GetRotDt());
        Print(f.GetRotDt2());
        Print(f.GetAngVelLocal());
        Print(f.GetAngAccLocal());
        Print(f.GetRotMatDt());
        Print(f.GetRotMatDt2());
        Print(f.PointSpeedLocalToParent(p));
        Print(f.PointAccelerationLocalToParent(p));
        Print(f.TransformPointLocalToParent(p));
        Print(f.PointSpeedLocalToParent(p, v));
        Print(f.PointAccelerationLocalToParent(p, v, acc));
        Print(f.TransformPointParentToLocal(p));
        Print(f.PointSpeedParentToLocal(p, v));
        Print(f.PointAccelerationParentToLocal(p, v, acc));
        std::cout << '\n';
        Motion from_rates(f.GetPos(), f.GetRot());
        from_rates.SetCoordsysDt(f.GetCoordsysDt());
        from_rates.SetCoordsysDt2(f.GetCoordsysDt2());
        Check(f == from_rates && !(f != from_rates));
        from_rates.SetRotDt(f.GetRotDt());
        from_rates.SetRotDt2(f.GetRotDt2());
        Check(f.Equals(from_rates) && !f.Equals(from_rates, 0.) && f.Equals(from_rates, 1e-10));
    };
    trace(a);
    trace(b);
    trace(a * b);
    trace(a.TransformParentToLocal(b));
    trace(a.GetInverse());
    trace(a >> b);
    Pose fixed(b.GetCoordsys());
    Motion assigned(a);
    assigned = fixed;
    trace(assigned);
    trace(fixed * a);
    trace(Motion(a * fixed));
    trace(p * a);
    trace(b.GetRot() * a);
    trace(Motion(b.GetCoordsys()));
    Motion from_matrix(p, b.GetRotMat());
    Check((from_matrix.GetRotMat() - b.GetRotMat()).norm() < 1e-12);

    Motion tmp(a);
    tmp *= b;
    Check(tmp == a.TransformLocalToParent(b));
    tmp = a;
    tmp >>= b;
    Check(tmp == b * a);
    tmp = a;
    tmp >>= fixed;
    Check(tmp == (a >> fixed) && tmp == fixed * a);
    tmp = a;
    tmp >>= b.GetCoordsys();
    Check(tmp == (a >> b.GetCoordsys()) && tmp == b.GetCoordsys() * a);
    tmp = a;
    tmp >>= p;
    Check(tmp == (a >> p) && tmp == p * a);
    tmp = a;
    tmp >>= b.GetRot();
    Check(tmp == (a >> b.GetRot()) && tmp == b.GetRot() * a);
    tmp = a;
    tmp.Invert();
    Check(tmp == a.GetInverse());
}

int main() {
    std::cout << std::setprecision(17);
    auto a = Make({-1.25, 2., .75}, {-.5, .5, -.5, -.5}, false);
    auto b = Make({2., -.25, 1.5}, {0., 0., -1., 0.}, true);
    Case(0, a, b);
    Case(1, b, a);
    Case(2, Motion(), a);
    Case(3, b, Motion());
    Case(4, Make({-.5, .75, 1.}, {1., -3., 2., -4.}, false),
            Make({.25, -.375, .125}, {-2., 1., -1., 3.}, true));
}
CPP
"$compiler" -std=c++17 -g0 -O0 -DNDEBUG -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/cpp.csv"
awk -F, 'NF != 115 || tolower($0) ~ /nan|inf/ { exit 1 } END { if (NR != 60) exit 1 }' "$out/cpp.csv"
