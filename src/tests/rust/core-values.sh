#!/usr/bin/env bash
# Usage: bash core-values.sh BUILD OUT against shared Chrono_core.
# Value copy, assignment, reset and cache behavior with raw scalar inputs.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/values.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include "chrono/core/ChFrameMoving.h"
#include "chrono/core/ChVector2.h"

using namespace chrono;

void emit(double s) { std::cout << ',' << s; }
void emit(const ChVector2d& v) { emit(v.x()); emit(v.y()); }
void emit(const ChVector3d& v) { emit(v.x()); emit(v.y()); emit(v.z()); }
void emit(const ChQuaterniond& q) { emit(q.e0()); emit(q.e1()); emit(q.e2()); emit(q.e3()); }
void emit(const ChFrame<>& f) { emit(f.GetPos()); emit(f.GetRot()); }

template<class V>
void values(const V& v, double s) {
    V a;
    emit(a);
    emit(V(s));
    V b(v);
    emit(b);
    a.Set(b);
    b.Set(s);
    emit(a);
    emit(b);
    a = b;
    b.SetNull();
    emit(a);
    emit(b);
    emit(+v);
}

int main() {
    std::cout << std::setprecision(17);
    for (int i = 0; i < 6; ++i) {
        ChVector3d v(1.5-i, i*.125, 2*i-5);
        ChQuaterniond q(.5, -.5, i%2 == 0 ? .5 : -.5, .5);
        const double s = i*.5-1;
        std::cout << s;
        emit(v);
        emit(q);
        values(ChVector2d(v.x(), v.y()), s);
        values(v, s);
        emit(VNULL); emit(VECT_X); emit(VECT_Y); emit(VECT_Z);

        ChFrame<> base(v,q);
        ChFrame<> copy(base);
        ChFrame<> assigned;
        assigned = copy;
        copy.SetPos(ChVector3d(s));
        copy.SetRot(Q_FLIP_AROUND_X);
        emit(base); emit(assigned); emit(copy);
        emit(copy.TransformPointLocalToParent(v));
        emit(assigned.TransformPointLocalToParent(v));

        ChFrameMoving<> motion(base);
        motion.SetPosDt(v);
        motion.SetPosDt2(ChVector3d(s));
        ChFrameMoving<> temp(motion);
        ChFrameMoving<> result;
        result = temp;
        temp.SetPosDt(VECT_Z);
        emit(result);
        emit(result.GetPosDt());
        emit(result.GetPosDt2());
        emit(temp.GetPosDt());
        emit(motion.GetPosDt());
        std::cout << '\n';
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/values.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/values"
"$out/values" > "$out/cpp.csv"
