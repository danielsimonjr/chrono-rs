#!/usr/bin/env bash
# Usage: bash core-jerk.sh BUILD OUT. Rows: limited, q0,q1,v0,v1, three inputs,
# feasible, six times, three limits, three reached values, time, four samples.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/jerk.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include "chrono/functions/ChFunctionConstJerk.h"
using namespace chrono;

void emit(bool limited, double q0, double q1, double v0, double v1, double a, double b, double c) {
    bool ok = true;
    ChFunctionConstJerk f;
    if (!limited)
        f.Setup(q0,q1,v0,v1,a,b,c);
    else if (v0 == 0 && v1 == 0)
        f.Setup(q0,q1,a,b,c);
    else
        f.Setup(ok,q0,q1,v0,v1,a,b,c);
    double t,ta,tv,td,tj1,tj2,vmax,amax,jmax,v,acc,dec;
    f.GetTimes(t,ta,tv,td,tj1,tj2);
    f.GetImposedLimits(vmax,amax,jmax);
    f.GetReachedLimits(v,acc,dec);
    auto sample = [&](double x) {
        std::cout << limited << ',' << q0 << ',' << q1 << ',' << v0 << ',' << v1
                  << ',' << a << ',' << b << ',' << c << ',' << ok
                  << ',' << t << ',' << ta << ',' << tv << ',' << td << ',' << tj1 << ',' << tj2
                  << ',' << vmax << ',' << amax << ',' << jmax
                  << ',' << v << ',' << acc << ',' << dec << ',' << x
                  << ',' << f.GetVal(x) << ',' << f.GetDer(x)
                  << ',' << f.GetDer2(x) << ',' << f.GetDer3(x) << '\n';
    };
    if (!ok) { sample(0); return; }
    sample(-0.125);
    sample(0);
    for (int i=0; i<16; ++i)
        sample((i+0.5)*t/16.);
    sample(t);
    sample(t+0.125);
    if (!limited)
        for (double x : {tj1,ta-tj1,ta,ta+tv,t-td+tj2,t-tj2})
            sample(x);
}

int main() {
    std::cout << std::setprecision(17);
    emit(false,1,7,0,0,4,1,0.25);
    emit(false,5,-1,-0.5,-0.25,4,1,0.25);
    emit(true,0,10,0,0,2,4,16);
    emit(true,0,-10,0,0,1,8,4);
    emit(true,0,3,0,0,5,2,8);
    emit(true,0,0.125,0,0,5,4,8);
    emit(true,2,11,0.5,1.75,2,2,8);
    emit(true,2,-1,-0.25,-0.5,5,2,8);
    emit(true,0,0.01,0,1,3,2,8);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/jerk.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/jerk"
"$out/jerk" > "$out/cpp.csv"
