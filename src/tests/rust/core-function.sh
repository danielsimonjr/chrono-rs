#!/usr/bin/env bash
# Usage: bash core-function.sh BUILD OUT (shared Chrono_core).
# cpp.csv: case, x, weight, three motion coefficients, order, GetDerN,
# extrema, mean, RMS, integral, table length, value and three derivatives.
# cpp.txt: exact ASCII output, including delimiter and exponent switches.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/core-function.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include "chrono/functions/ChFunction.h"

using namespace chrono;

double Cubic(double x) {
    return ((x - 2) * x + 1) * x - 4;
}

// Only one derivative is supplied. Others inherit Chrono's nested differences.
struct WithSlope : ChFunction {
    WithSlope* Clone() const override { return new WithSlope(*this); }
    double GetVal(double x) const override { return Cubic(x); }
    double GetDer(double x) const override { return (3 * x - 4) * x + 1; }
};

struct WithAcceleration : ChFunction {
    WithAcceleration* Clone() const override { return new WithAcceleration(*this); }
    double GetVal(double x) const override { return Cubic(x); }
    double GetDer2(double x) const override { return 6 * x - 4; }
};

void Trace(int id, ChFunction& f, std::ostream& text) {
    constexpr double a = -.375, b = .75, h = .1875;
    auto table = f.SampleUpToDerN(a, b, h, 3);
    if (table.rows() != 6 || table.cols() != 5)
        throw std::runtime_error("unexpected sample matrix");
    for (int i = 0; i < table.rows(); ++i) {
        int d = i - 1;
        auto x = table(i, 0);
        f.Update(x);
        if (f(x) != table(i, 1))
            throw std::runtime_error("GetVal alias mismatch");
        std::cout << id << ',' << x << ',' << f.GetWeight(x)
                  << ',' << f.GetPositiveAccelerationCoeff() << ',' << f.GetNegativeAccelerationCoeff()
                  << ',' << f.GetVelocityCoefficient() << ',' << d << ',' << f.GetDerN(x, d)
                  << ',' << f.GetMax(a, b, h, d) << ',' << f.GetMin(a, b, h, d)
                  << ',' << f.GetMean(a, b, h, d) << ',' << f.GetSquaredMean(a, b, h, d)
                  << ',' << f.GetIntegral(a, b, h, d) << ',' << table.rows();
        for (int j = 1; j < table.cols(); ++j)
            std::cout << ',' << table(i, j);
        std::cout << '\n';
    }
    f.OutputToASCIIFile(text, -.45, .933, 12, id % 2 ? '\t' : ',');
}

int main(int argc, char** argv) {
    if (argc != 2) return 1;
    std::ofstream text(argv[1]);
    text.exceptions(std::ios::badbit | std::ios::failbit);
    std::cout << std::setprecision(17);
    auto cubic = std::make_shared<ChFunctionLambda>(Cubic);
    WithSlope slope;
    WithAcceleration acceleration;
    ChFunctionPoly23 poly23(3, -.25, .75);
    ChFunctionPoly345 poly345(-2, 1);
    ChFunctionConstAcc cruise(2, .25, .75, 1);
    ChFunctionConstAcc triangle(-1.25, .375, .375, 1.25);
    Trace(0, *cubic, text);
    Trace(1, slope, text);
    Trace(2, acceleration, text);
    Trace(3, poly23, text);
    Trace(4, poly345, text);
    Trace(5, cruise, text);
    Trace(6, triangle, text);

    ChFunctionIntegral integral;
    integral.SetIntegrandFunction(cubic);
    integral.SetInterval(-.5, 1);
    integral.SetNumSamples(9);
    integral.SetOffsetVal(.5);
    integral.Setup();
    Trace(7, integral, text);

    integral.SetIntegrandFunction(std::make_shared<ChFunctionRamp>(3, -.25));
    integral.SetStartArg(-.125);
    integral.SetEndArg(.625);
    integral.SetNumSamples(7);
    integral.SetOffsetVal(-1);
    integral.SetOrder(3);
    integral.Setup();
    Trace(8, integral, text);

    // Small, large, signed-zero and rounding-sensitive defaultfloat fields.
    ChFunctionLambda identity([](double x) { return x; });
    identity.OutputToASCIIFile(text, -0., .00013, 9, '|');
    identity.OutputToASCIIFile(text, 99999996., 100000004., 9, ',');
    identity.OutputToASCIIFile(text, 9.99999999e-5, 1.00000003e-4, 3, ':');
    identity.OutputToASCIIFile(text, -1.25e108, 1.25e108, 5, ' ');
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$out/cpp.txt" > "$out/cpp.csv"
awk -F, 'NF != 18 || tolower($0) ~ /nan|inf/ {exit 1} END {if (NR != 54) exit 1}' "$out/cpp.csv"
test "$(wc -l < "$out/cpp.txt")" -eq 134
