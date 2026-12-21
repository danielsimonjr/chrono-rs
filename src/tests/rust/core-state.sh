#!/usr/bin/env bash
# Usage: bash core-state.sh BUILD OUT
# Per line: body count, number of velocities, x, v, dy, x+dx, x-dx,
# packed y+dy, recovered dx, and four raw operations on both x and dx.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/state.cpp" <<'CPP'
#include <cmath>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
#include "chrono/physics/ChShaft.h"
#include "chrono/physics/ChSystemNSC.h"

using namespace chrono;

void require(bool condition) {
    if (!condition)
        throw std::runtime_error("unexpected C++ state");
}

void emit(ChVectorConstRef value) {
    for (int i = 0; i < value.size(); ++i)
        std::cout << ',' << value[i];
}

template <class State>
void arithmetic(State value, ChIntegrable* system) {
    State copy;
    require(copy.size() == 1 && !copy.GetIntegrable());
    copy.setZero(value.size() + 1, system);
    require(copy.isZero() && copy.GetIntegrable() == system);
    copy = value.segment(0, value.size());
    ChVectorDynamic<> rhs = ChVectorDynamic<>::Constant(value.size(), 0.375);
    auto add = copy.operator+(rhs);
    auto sub = copy.operator-(rhs);
    auto neg = -copy;
    auto mul = copy * -1.25;
    require(add.GetIntegrable() == system && sub.GetIntegrable() == system &&
            neg.GetIntegrable() == system && mul.GetIntegrable() == system);
    emit(add);
    emit(sub);
    emit(neg);
    emit(mul);
}

void run(int count, double angle) {
    ChSystemNSC sys;
    sys.SetNumThreads(1, 1, 1);
    for (int i = 0; i < count; ++i) {
        auto body = std::make_shared<ChBody>();
        body->SetPos({1.25 + i, -0.5, 3.0 - i});
        body->SetRot(QuatFromAngleZ(0.7 - i) * QuatFromAngleY(0.1 + i));
        body->SetPosDt({-2.0, 0.5 * i, 1.0});
        body->SetAngVelLocal({0.2, -0.3, 1.5 + i});
        sys.AddBody(body);
    }
    for (int i = 0; i < 2; ++i) {
        auto shaft = std::make_shared<ChShaft>();
        shaft->SetPos(1.25 - i);
        shaft->SetPosDt(1.5 + i);
        sys.AddShaft(shaft);
    }
    sys.Setup();
    sys.Update(UpdateFlags::UPDATE_ALL);
    ChIntegrable& first = sys;
    ChState x(&sys), y(&sys);
    ChStateDelta v(&sys), a(&sys), dy(&sys);
    sys.StateSetup(x, v, a);
    first.StateSetup(y, dy);
    double time = 0;
    sys.StateGather(x, v, time);
    first.StateGather(y, time);
    int nv = v.size();
    require(nv == 6 * count + 2 && x.size() == nv + count && a.size() == nv &&
            y.size() == x.size() + nv && dy.size() == 2 * nv);
    for (int i = 0; i < 2 * nv; ++i)
        dy[i] = 0.0625 * (i - 7) + 0.025 * angle;
    for (int i = 0; i < count; ++i)
        dy.segment(i * 6 + 3, 3) = ChVector3d(0.6 * angle, 0, (i ? -0.8 : 0.8) * angle).eigen();
    ChStateDelta dx(dy.head(nv), &sys);
    ChState plus = x + dx, minus = x - dx, packed = y + dy;
    ChState other(x);
    other += dx;
    require(plus.isApprox(other) && plus.isApprox(dx + x));
    other = x;
    other -= dx;
    require(minus.isApprox(other) && minus.isApprox(dx - x));
    ChStateDelta recovered(nv, &sys);
    const_cast<ChAssembly&>(sys.GetAssembly()).IntStateGetIncrement(0, plus, x, 0, recovered);
    std::cout << count << ',' << nv;
    emit(x);
    emit(v);
    emit(dy);
    emit(plus);
    emit(minus);
    emit(packed);
    emit(recovered);
    arithmetic(x, &sys);
    arithmetic(dx, &sys);
    ChStateDelta scaled(dx);
    scaled *= -1.25;
    require(scaled.isApprox(dx * -1.25));
    std::cout << '\n';
}

int main() {
    std::cout << std::setprecision(17);
    for (int count : {0, 1, 2})
        for (double angle : {0., 1e-16, 1e-6, -0.85, 3.141592653589793, 4.25})
            run(count, angle);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/state.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/state"
OMP_NUM_THREADS=${OMP_NUM_THREADS:-1} "$out/state" > "$out/core-state.csv"
