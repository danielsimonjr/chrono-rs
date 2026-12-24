#!/usr/bin/env bash
# Usage: bash core-setpoint.sh BUILD OUT (shared Chrono_core)
# cpp.csv: kind, operation, argument, query time, resulting mode,
# input value[4], velocity[3], acceleration[3], then the same output fields.
# Scalars and vectors occupy the leading entries with zeros in unused columns.
# Kinds 0/1/2 are scalar, position, rotation. Operations 0..5 are sample, set,
# override derivatives, reset, set mode, update from callback. Modes 0..3 are
# zero, first, second and override. Scalar always uses 0.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/core-setpoint.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/functions/ChFunctionSetpoint.h"
#include "chrono/functions/ChFunctionPositionSetpoint.h"
#include "chrono/functions/ChFunctionRotationSetpoint.h"
#include <array>
#include <iomanip>
#include <iostream>

using namespace chrono;
using Position = ChFunctionPositionSetpoint;
using Rotation = ChFunctionRotationSetpoint;
using Value = std::array<double, 4>;

class Scalar : public ChFunctionSetpointCallback {
  public:
    double SetpointCallback(double x) override { return (x - .25) * x + .125; }
};

void triple(ChVector3d v) {
    std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
}

void fields(Value value, ChVector3d v, ChVector3d a) {
    for (double x : value) std::cout << ',' << x;
    triple(v);
    triple(a);
}

void run(int kind) {
    Scalar scalar;
    Position position;
    Rotation rotation;
    auto event = [&](int op, double arg, double t, Value value = {},
                     ChVector3d v = VNULL, ChVector3d a = VNULL) {
        ChVector3d p(value[0], value[1], value[2]);
        ChQuaterniond q(value[0], value[1], value[2], value[3]);
        if (kind == 0) {
            if (op == 1) scalar.SetSetpoint(value[0], arg);
            if (op == 2) scalar.SetSetpointAndDerivatives(value[0], v.x(), a.x());
            if (op == 5) scalar.Update(arg);
        } else if (kind == 1) {
            if (op == 1) position.SetSetpoint(p, arg);
            if (op == 2) position.SetSetpointAndDerivatives(p, v, a);
            if (op == 3) position.Reset(arg);
            if (op == 4) position.SetMode(static_cast<Position::eChSetpointMode>(int(arg)));
        } else {
            if (op == 1) rotation.SetSetpoint(q, arg);
            if (op == 2) rotation.SetSetpointAndDerivatives(q, v, a);
            if (op == 3) rotation.Reset(arg);
            if (op == 4) rotation.SetMode(arg == 3 ? Rotation::OVERRIDE : static_cast<Rotation::eChSetpointMode>(int(arg)));
        }
        int mode = 0;
        if (kind == 1) mode = int(position.GetMode());
        if (kind == 2) mode = rotation.GetMode() == Rotation::OVERRIDE ? 3 : int(rotation.GetMode());
        std::cout << kind << ',' << op << ',' << arg << ',' << t << ',' << mode;
        fields(value, v, a);
        if (kind == 0)
            fields({scalar.GetVal(t)}, {scalar.GetDer(t),0,0}, {scalar.GetDer2(t),0,0});
        if (kind == 1) {
            auto x = position.GetPos(t);
            fields({x.x(),x.y(),x.z()}, position.GetLinVel(t), position.GetLinAcc(t));
        }
        if (kind == 2) {
            auto x = rotation.GetQuat(t);
            fields({x.e0(),x.e1(),x.e2(),x.e3()}, rotation.GetAngVel(t), rotation.GetAngAcc(t));
        }
        std::cout << '\n';
    };

    event(0, 0, -1);
    if (kind == 0) {
        event(1, 0, .125, {2});
        event(1, .5, .625, {4});
        event(1, .5, 3, {-1});
        event(1, .375, -.5, {8});
        event(1, .625, 0, {7.75});
        event(2, 0, -2, {-1}, {3,0,0}, {9,0,0});
        event(0, 0, 100);
        event(1, .75, 1, {8});
        event(2, 0, 0, {1}, {-2,0,0}, {-6,0,0});
        event(1, .75, 5, {12});
        event(5, 1, 3);
        event(5, 1.5, .25);
        return;
    }

    const Value x = kind == 1 ? Value{3,1,-2} : Value{.5,.5,-.5,.5};
    const Value y = kind == 1 ? Value{1,2,.5} : Value{0,1,0,0};
    const Value z = kind == 1 ? Value{-2,3,-1} : Value{-.5,-.5,-.5,.5};
    event(1, 0, 1, x);
    event(1, .5, .25, y);
    event(0, 0, .75);
    event(1, .5, .5, z);
    event(0, 0, .85);
    event(1, .25, .75, x);
    event(1, .75, .875, z);
    event(1, -.25, .125, y);
    event(1, 0, -.125, x);
    event(4, 0, .125);  // SetMode alone does not clear stored derivatives
    event(1, 1, 3, y);
    event(1, 1, -2, z);
    if (kind == 1) {
        event(4, 2, .5);
        event(1, 1.25, 1.125, x);
        event(1, 2, 2.25, y);
        event(1, 2, 1.85, z);
        event(0, 0, 2.75);
    }
    event(2, 0, -2, x, {-1,3,.25}, {4,2,-1});
    event(0, 0, 50);
    event(4, 1, 2.75);
    event(1, 3, 2.875, y);
    event(4, 3, 3.125);
    event(1, 4, 5, z);
    event(3, 1, 0);
    event(4, 1, 0);
    event(1, 1, 1.125, x); // Reset(S) sets previous time to zero
    event(1, 2, 1.5, y);
    event(1, 2.25, 2.375, z);
    if (kind == 2) {
        event(3, 0, 0);
        event(1, .5, .25, {-0.8,0,0.6,0}); // no hemisphere flip
        event(3, 0, 0);
        event(1, .25, .5, {1,1e-18,0,0});
    }
}

int main() {
    std::cout << std::setprecision(17);
    for (int i = 0; i < 3; ++i) run(i);
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/cpp.csv"
