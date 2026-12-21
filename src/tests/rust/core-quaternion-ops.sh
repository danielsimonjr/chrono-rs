#!/usr/bin/env bash
# Usage: bash core-quaternion-ops.sh BUILD OUT. Each headerless row starts
# with unit q, general p, v, fixed axis, angle, speed, acceleration, scale.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/quaternion-ops.cpp" <<'CPP'
#include <cmath>
#include <iomanip>
#include <iostream>
#include <fstream>
#include <stdexcept>
#include "chrono/core/ChQuaternion.h"

using namespace chrono;

void emit(double v) {
    if (!std::isfinite(v)) throw std::runtime_error("invalid quaternion sample");
    std::cout << ',' << v;
}
void emit(const ChQuaterniond& q) { emit(q.e0()); emit(q.e1()); emit(q.e2()); emit(q.e3()); }
void emit(const ChVector3d& v) { emit(v.x()); emit(v.y()); emit(v.z()); }

// Check that static helpers and in-place forms agree with the values
// exported below. These are exact comparisons for the dyadic inputs p.
void aliases(const ChQuaterniond& q, const ChQuaterniond& p, double scale) {
    auto require = [](bool ok) {
        if (!ok) throw std::runtime_error("quaternion API disagreement");
    };
    ChQuaterniond a;
    require(a.IsNull() && !Qnotnull(a));
    a.SetUnit(); require(a.IsIdentity() && a == QUNIT);
    a.SetNull(); require(a == QNULL);
    a.Set(scale); require(a == ChQuaterniond(scale, scale, scale, scale));
    a.SetScalar(q.e0()); a.SetVector(q.GetVector());
    require(a.Equals(q) && Qequal(a, q));
    a.Set(q); a += p; require(a == Qadd(q, p));
    a.Set(q); a -= p; require(a == Qsub(q, p));
    a.Set(q); a *= p; require(a == Qcross(q, p));
    a.Set(q); a >>= p; require(a == Qcross(p, q));
    a.Set(q); a /= p; require(a == q/p);
    a.Set(p); a *= scale; require(a == Qscale(p, scale));
    a.Set(p); a /= scale; require(a == p/scale);
    a.Add(q, p); require(a == q+p);
    a.Sub(q, p); require(a == q-p);
    a.Mul(p, scale); require(a == p*scale);
    a.Conjugate(p); require(a == Qconjugate(p));
    a.Conjugate(); require(a == p);
    require(a.Normalize() && a == Qnorm(p) && Qlength(p) == p.Length());
    require(VaxisXfromQuat(q) == q.GetAxisX());
}

void test(ChQuaterniond q, ChQuaterniond p, ChVector3d v, ChVector3d axis, double angle,
          double speed, double accel, double scale) {
    aliases(q, p, scale);
    std::cout << q.e0();
    emit(q.GetVector()); emit(p); emit(v); emit(axis);
    emit(angle); emit(speed); emit(accel); emit(scale);

    // Include both operand orders, true multiplicative inverse, and the
    // component-wise division overload (different even for unit inputs).
    emit(-q); emit(q+p); emit(q-p); emit(q*p); emit(q>>p); emit(q/p);
    emit(p*scale); emit(p/scale); emit(q^p);
    emit(p.Length()); emit(p.Length2()); emit(p.LengthInf());
    emit(p.GetNormalized()); emit(!p); emit(p.GetInverse());
    emit(q==p); emit(q<p); emit(q<=p); emit(q>p); emit(q>=p); emit(q.Equals(p, .5));

    emit(q.Rotate(v)); emit(q.RotateBack(v)); emit(q.GetAxisX()); emit(q.GetAxisY()); emit(q.GetAxisZ());
    ChQuaterniond temp;
    temp.SetFromRotVec(v); emit(temp); emit(q.GetRotVec());
    temp.SetFromAngleAxis(angle, axis); emit(temp);
    double theta;
    ChVector3d direction;
    q.GetAngleAxis(theta, direction); emit(theta); emit(direction);
    temp.SetFromCardanAnglesXYZ(v); emit(temp); emit(q.GetCardanAnglesXYZ());
    temp.SetFromCardanAnglesZYX(v); emit(temp); emit(q.GetCardanAnglesZYX());

    ChQuaterniond dt, dt2;
    dt.SetDtFromAngleAxis(q, speed, axis);
    dt2.SetDt2FromAngleAxis(q, dt, accel, axis);
    emit(dt); emit(dt2);
    ChVector3d w;
    dt.GetAngVelAbs(w,q); emit(w);
    dt.GetAngVelRel(w,q); emit(w);
    std::cout << '\n';
}

int main(int argc, char** argv) {
    if (argc != 2) return 1;
    std::ofstream constants(argv[1]);
    constants << std::setprecision(17);
    for (const auto& q : {QNULL, QUNIT, Q_ROTATE_Y_TO_X, Q_ROTATE_Y_TO_Z, Q_ROTATE_X_TO_Y, Q_ROTATE_X_TO_Z, Q_ROTATE_Z_TO_Y, Q_ROTATE_Z_TO_X, Q_FLIP_AROUND_X, Q_FLIP_AROUND_Y, Q_FLIP_AROUND_Z}) {
        constants << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3() << '\n';
    }
    if (!constants.flush()) return 1;
    std::cout << std::setprecision(17);
    const ChQuaterniond mixed(-.125, 1.5, -.5, .75);
    test(QUNIT, {2,3,4,5}, {0,0,0}, {0,1,0}, 0, 0, 0, 2);
    test(-QUNIT, {-2,-3,-4,-5}, {1e-16,-1e-16,0}, {0,0,1}, 6.25, 2, -3, -.5);
    test(Q_FLIP_AROUND_X, {1,1,2,3}, {1,2,.5}, {0,0,1}, -.6, 1, 2, .125);
    test(-Q_FLIP_AROUND_Y, mixed, {3,-2,-4}, {.6,.8,0}, 3.75, -2, 1, -4);
    test(Q_FLIP_AROUND_Z, mixed, {-.8,2.4,-3.8}, {1,0,0}, 1.5, .125, 2, 2.5);
    test({.5,.5,.5,.5}, {.5,.5,.5,.5}, {5,1,2}, {0,.8,.6}, 2.25, 3, 4, 1);
    test({-.5,.5,.5,.5}, {-.25,.25,.25,.25}, {.5,.75,1.25}, {.8,0,.6}, -2.75, 1, -4, 2);
    test({-.8,.36,.48,0}, mixed, {-.75,4,.25}, {0,-.6,.8}, -7, 2, -.5, 4);
    // Signed pole branches for rotation vectors versus principal angle-axis.
    test({-1,0,-1e-17,0}, mixed, {1e-17,0,0}, {0,1,0}, -1e-17, 3, -1, -2);
    test({-1,0,2e-15,0}, mixed, {2e-15,0,0}, {1,0,0}, 2e-15, -1, .5, .25);
    // Pitch lock at +pi/2 and -pi/2 using Chrono's quarter-turn constants.
    test(Q_ROTATE_Z_TO_X, mixed, {1.6,.5,-1}, {0,0,-1}, .5, 1, 1, .25);
    test(Q_ROTATE_X_TO_Z, mixed, {-2.3,1.7,-1}, {0,1,0}, -.5, -1, 1, -.25);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/quaternion-ops.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/quaternion-ops"
"$out/quaternion-ops" "$out/core-quaternion-constants.csv" > "$out/cpp.csv"
