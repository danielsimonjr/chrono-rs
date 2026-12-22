#!/usr/bin/env bash
# Usage: bash system-state.sh BUILD OUT
# Each row: model, stage, acceleration mode, time, input x/v/a, gathered
# x/v/a, then world angular velocity and acceleration for all three bodies.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/system.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
#include "chrono/physics/ChSystemNSC.h"

using namespace chrono;

void emit(ChVectorConstRef value) {
    for (int i = 0; i < value.size(); ++i)
        std::cout << ',' << value[i];
}

void run(int model) {
    ChSystemNSC sys;
    sys.SetNumThreads(1, 1, 1);
    for (int i = 0; i < 3; ++i) {
        auto body = std::make_shared<ChBody>();
        if (i == 1) {
            body->SetFixed(true);
            body->SetPos({2, 4, 8});
        }
        if (i == 2 && (model & 1)) {
            body->SetLimitSpeed(true);
            body->SetMaxLinVel(0.75f);
            body->SetMaxAngVel(1.25f);
        }
        sys.AddBody(body);
    }
    sys.Setup();
    sys.Update(UpdateFlags::UPDATE_ALL);
    ChIntegrable& first = sys;
    ChState x(&sys), y(&sys), read_x(&sys);
    ChStateDelta v(&sys), a(&sys), read_v(&sys), read_a(&sys), dy(&sys);
    sys.StateSetup(x, v, a);
    sys.StateSetup(read_x, read_v, read_a);
    first.StateSetup(y, dy);
    if (x.size() != 14 || v.size() != 12 || a.size() != 12)
        throw std::runtime_error("unexpected active body count");
    for (int j = 0; j < 7; ++j) {
        double t = 0.125 * (7 * model + j + 1);
        for (int i = 0; i < 2; ++i) {
            ChQuaternion<> q = QuatFromAngleY(0.4 * j - 0.6 * i) * QuatFromAngleZ(0.2 * j + t);
            if ((model & 2) && (j % 2))
                q = -q;
            x.segment<3>(7*i) = ChVector3d(t-i, 1.25*i, 0.75*j).eigen();
            x.segment<4>(7*i+3) = q.eigen();
        }
        for (int k = 0; k < 12; ++k) {
            v[k] = 0.3 * (k - 5) + 0.25 * j;
            a[k] = 0.5 * (k - j) - t;
        }
        int mode = j == 0 || j == 6 ? 1 : j == 3 ? 2 : 0;
        std::cout << model << ',' << j << ',' << mode << ',' << t;
        emit(x);
        emit(v);
        emit(a);
        if (j % 2) {
            y.head(14) = x;
            y.tail(12) = v;
            first.StateScatter(y, t, UpdateFlags::UPDATE_ALL);
        } else {
            sys.StateScatter(x, v, t, UpdateFlags::UPDATE_ALL);
        }
        if (mode == 1)
            sys.StateScatterAcceleration(a);
        if (mode == 2) {
            dy.head(12).setConstant(-32);
            dy.tail(12) = a;
            first.StateScatterDerivative(dy);
        }
        double gathered_time = 0;
        sys.StateGather(read_x, read_v, gathered_time);
        sys.StateGatherAcceleration(read_a);
        first.StateGather(y, gathered_time);
        if (gathered_time != t || !read_x.isApprox(y.head(14)) || !read_v.isApprox(y.tail(12)))
            throw std::runtime_error("packed state mismatch");
        emit(read_x);
        emit(read_v);
        emit(read_a);
        for (const auto& body : sys.GetBodies()) {
            emit(body->GetAngVelParent().eigen());
            emit(body->GetAngAccParent().eigen());
        }
        std::cout << '\n';
    }
}

int main() {
    std::cout << std::setprecision(17);
    for (int model = 0; model < 4; ++model)
        run(model);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/system.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/system"
OMP_NUM_THREADS=${OMP_NUM_THREADS:-1} "$out/system" > "$out/system-state.csv"
