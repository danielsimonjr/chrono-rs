#!/usr/bin/env bash
# Usage: bash core-operator.sh BUILD OUT. Rows: kind, x, value and derivatives 1..3.
# Codes 0..9 follow OpType, 10 mirror, 11 repeat, 12 derivative.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/operator.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include "chrono/functions/ChFunctionOperator.h"
#include "chrono/functions/ChFunctionMirror.h"
#include "chrono/functions/ChFunctionRepeat.h"
#include "chrono/functions/ChFunctionDerivative.h"
using namespace chrono;

// Scalar-only callbacks deliberately inherit ChFunction's forward differences.
struct Input : ChFunction {
    int kind;
    explicit Input(int k) : kind(k) {}
    Input* Clone() const override {return new Input(*this);}
    double GetVal(double x) const override {
        if (kind == 1) return 0.5*x + 1.25;
        if (kind == 2) return 2.;
        return x*x - 0.25;
    }
};

void emit(int code, const ChFunction& op) {
    for (double x : {-2., -0.75, -0.25, 0., 0.5, 0.75, 1.25, 2.})
        std::cout << code << ',' << x << ',' << op.GetVal(x) << ',' << op.GetDer(x)
                  << ',' << op.GetDer2(x) << ',' << op.GetDer3(x) << '\n';
}
int main() {
    std::cout << std::setprecision(17);
    auto first = std::make_shared<Input>(0);
    for (int i=0; i<10; ++i) {
        ChFunctionOperator op;
        op.SetOperationType(static_cast<ChFunctionOperator::OpType>(i));
        op.SetFirstOperandFunction(first);
        op.SetSecondOperandFunction(std::make_shared<Input>(i == 4 ? 2 : 1));
        emit(i, op);
    }
    ChFunctionMirror mirror;
    mirror.SetMirrorAxis(0.5);
    mirror.SetOperandFunction(first);
    emit(10, mirror);
    ChFunctionRepeat repeat(first, -0.25, 1.5, 0.25);
    emit(11, repeat);
    ChFunctionDerivative derivative;
    derivative.SetOrder(3);  // GetVal still calls GetDer in Chrono.
    derivative.SetOperandFunction(first);
    emit(12, derivative);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/operator.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/operator"
"$out/operator" > "$out/cpp.csv"
