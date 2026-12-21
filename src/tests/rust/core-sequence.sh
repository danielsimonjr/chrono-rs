#!/usr/bin/env bash
# Usage: bash src/tests/rust/core-sequence.sh BUILD OUT (shared Chrono_core)
# Headerless cpp.csv: case, x, value, d1, d2, d3, weight.
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/sequence.cpp" <<'CPP'
#include <cmath>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
#include "chrono/functions/ChFunctionSequence.h"
#include "chrono/functions/ChFunctionPoly.h"
#include "chrono/functions/ChFunctionFillet3.h"
// Already registered by the shared library.
#undef CH_FACTORY_REGISTER
#define CH_FACTORY_REGISTER(classname)
#include "chrono/functions/ChFunctionFillet3.cpp"
#include "chrono/functions/ChFunctionSequence.cpp"

using namespace chrono;
int main() {
    std::cout << std::setprecision(17);
    for (int id = 0; id < 6; ++id) {
        ChFunctionSequence seq;
        seq.SetStartArg(-.5);
        seq.SetClamped(id % 2 != 0);
        auto a = std::make_shared<ChFunctionPoly>();
        auto b = std::make_shared<ChFunctionPoly>();
        a->SetCoefficients({2., -1., .5, .25});
        b->SetCoefficients({-3., 2., -1.});
        if (id == 5)
            seq.InsertFunct(std::make_shared<ChFunctionFillet3>(), 1., .5);
        else
            seq.InsertFunct(a, 1., .5, id == 2, id == 2, id == 2);
        if (id == 4)
            seq.InsertFunct(std::make_shared<ChFunctionFillet3>(), .5, 2.);
        else
            seq.InsertFunct(b, .5, 2., id == 1 || id == 3, id == 1 || id == 2, id == 1 || id == 3);
        if (id == 5)
            seq.InsertFunct(std::make_shared<ChFunctionFillet3>(), 1., -1.);
        else
            seq.InsertFunct(a, 1., -1., id != 0, id != 0, id != 0);
        for (double x : {-1., -.5, -.375, 0., .499998, .5, .625, .75, .999998, 1., 1.25, 1.75, 1.999998, 2., 3.}) {
            std::cout << id << ',' << x;
            for (double v : {seq.GetVal(x), seq.GetDer(x), seq.GetDer2(x), seq.GetDer3(x), seq.GetWeight(x)}) {
                if (!std::isfinite(v))
                    throw std::runtime_error("Non-finite sequence sample");
                std::cout << ',' << v;
            }
            std::cout << '\n';
        }
    }
}
CPP
# Fillet3::Setup writes only the nonzero entries of its Eigen system.
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -DEIGEN_INITIALIZE_MATRICES_BY_ZERO -I"$root/src" -I"$build" -isystem "$eigen" "$out/sequence.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/sequence"
"$out/sequence" > "$out/cpp.csv"
