#!/usr/bin/env bash
# Usage: bash core-calculus.sh BUILD OUT (shared Chrono_core)
# Headerless cpp.csv: phase, start, end, samples, offset, integral order,
# integrand order, outer order, x, then value/d1/d2/d3 for each of
# D(polynomial), Integral(D(polynomial)), D(Integral(D(polynomial))).
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/core-calculus.XXXXXXXX")
trap 'rm -rf "$tmp"' EXIT
cat > "$tmp/integral.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <memory>
#include "chrono/functions/ChFunctionIntegral.h"
#include <array>
#include <cmath>
#include <stdexcept>
#include "chrono/functions/ChFunctionDerivative.h"
#include "chrono/functions/ChFunctionPoly.h"

using namespace chrono;
void record(int phase, const ChFunctionDerivative& outer) {
    auto i = std::dynamic_pointer_cast<ChFunctionIntegral>(outer.GetOperandFunction());
    auto d = std::dynamic_pointer_cast<ChFunctionDerivative>(i->GetIntegrandFunction());
    for (double x : {-1.25, -1., -.75, -.5, -.125, 0., .25, .625, .75, 1., 1.25}) {
        std::cout << phase << ',' << i->GetStart() << ',' << i->GetEnd() << ',' << i->GetNumSamples()
                  << ',' << i->GetOffsetVal() << ',' << i->GetOrder() << ',' << d->GetOrder()
                  << ',' << outer.GetOrder() << ',' << x;
        for (const ChFunction* f : std::array<const ChFunction*, 3>{d.get(), i.get(), &outer}) {
            for (double v : {f->GetVal(x), f->GetDer(x), f->GetDer2(x), f->GetDer3(x)}) {
                if (!std::isfinite(v))
                    throw std::runtime_error("non-finite function trace");
                std::cout << ',' << v;
            }
        }
        std::cout << '\n';
    }
}

int main() {
    std::cout << std::setprecision(17);
    auto p = std::make_shared<ChFunctionPoly>();
    p->SetCoefficients({2., -.75, .25});
    auto q = std::make_shared<ChFunctionPoly>();
    q->SetCoefficients({0., .5, -1.});
    auto d = std::make_shared<ChFunctionDerivative>();
    d->SetOperandFunction(p);
    auto i = std::make_shared<ChFunctionIntegral>();
    i->SetIntegrandFunction(d);
    i->SetInterval(-.5, 1.);
    i->SetNumSamples(9);
    i->SetOffsetVal(.25);
    i->Setup();
    ChFunctionDerivative outer;
    outer.SetOperandFunction(i);
    std::unique_ptr<ChFunctionDerivative> clone(outer.Clone());
    record(0, outer);
    d->SetOrder(-3);
    outer.SetOrder(8);
    i->SetOrder(0);
    i->SetOffsetVal(-2.);
    d->SetOperandFunction(q);
    record(1, outer); // old integral values survive offset and operand edits
    i->SetInterval(-1., .75);
    record(2, outer); // rescale the old table to new coordinates
    i->Setup();
    record(3, outer);
    i->SetNumSamples(9);
    record(4, outer); // resizing, even to the same count, clears the table
    i->SetNumSamples(5);
    i->Setup();
    record(5, outer);
    d = std::make_shared<ChFunctionDerivative>();
    d->SetOperandFunction(p);
    i->SetIntegrandFunction(d);
    i->SetStartArg(-.75);
    i->SetEndArg(.625);
    record(6, outer);
    i->Setup();
    record(7, outer);
    record(8, *clone);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/integral.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/integral"
"$tmp/integral" > "$out/cpp.csv"
