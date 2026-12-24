#!/usr/bin/env bash
# Usage: bash src/tests/rust/core-quaternion.sh BUILD OUT (shared Chrono_core)
# Headerless cpp.csv: local flag, q, omega, alpha, dq, ddq, parent omega/alpha,
# local omega/alpha, q (positive real part) and dq, ddq recovered from vectors.
# The last eight fields are zero placeholders when q.w=0 (singular).
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/quaternion.cpp" <<'CPP'
#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <vector>
#include "chrono/core/ChFrameMoving.h"

using namespace chrono;

void print(const ChVector3d& v) {
    if (!std::isfinite(v.Length()))
        throw std::runtime_error("Non-finite vector");
    std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
}

void print(const ChQuaterniond& q) {
    if (!std::isfinite(q.e0()))
        throw std::runtime_error("Non-finite quaternion");
    std::cout << ',' << q.e0();
    print(q.GetVector());
}

int main() {
    std::cout << std::setprecision(17);
    const std::vector<ChQuaterniond> rotations = {
        {1,0,0,0}, {0,0,1,0}, {.8,.6,0,0}, {-.5,.5,-.5,.5},
        ChQuaterniond(1,-3,7,2).GetNormalized(), ChQuaterniond(-1,5,-8,4).GetNormalized()
    };
    for (const auto& q : rotations) {
        for (bool local : {false,true}) {
            for (int i = 0; i < 3; ++i) {
                ChVector3d w = i == 0 ? VNULL : ChVector3d(1.125,-3.25,2.75);
                ChVector3d a = i == 1 ? VNULL : ChVector3d(-7.5,2.25,.125);
                auto dq = local ? QuatDtFromAngVelRel(w,q) : QuatDtFromAngVelAbs(w,q);
                auto ddq = local ? QuatDt2FromAngAccRel(a,q,dq) : QuatDt2FromAngAccAbs(a,q,dq);
                ChFrameMoving<> frame(VNULL,q);
                frame.SetRotDt(dq);
                frame.SetRotDt2(ddq);
                std::cout << local;
                print(q);
                print(w);
                print(a);
                print(dq);
                print(ddq);
                print(frame.GetAngVelParent());
                print(frame.GetAngAccParent());
                print(frame.GetAngVelLocal());
                print(frame.GetAngAccLocal());
                print(QuatFromImaginary(q.GetVector()));
                if (q.e0() != 0) {
                    auto recovered = QuatDtFromImaginary(dq.GetVector(),q);
                    print(recovered);
                    print(QuatDt2FromImaginary(ddq.GetVector(),q,recovered));
                } else {
                    print(ChQuaterniond(0,0,0,0));
                    print(ChQuaterniond(0,0,0,0));
                }
                std::cout << '\n';
            }
        }
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -I"$root/src" -I"$build" -isystem "$eigen" \
    "$out/quaternion.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/quaternion"
"$out/quaternion" > "$out/cpp.csv"
