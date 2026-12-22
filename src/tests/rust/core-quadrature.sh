#!/usr/bin/env bash
# Usage: bash core-quadrature.sh BUILD OUT. CSV columns are domain, order, integral.
# Domain 1/2/3 is interval/rectangle/box, 4/5 is triangle/tetrahedron.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/quadrature.cpp" <<'CPP'
#include <cmath>
#include <iomanip>
#include <iostream>
#include "chrono/core/ChQuadrature.h"
using namespace chrono;

struct Scalar : ChIntegrand1D<>, ChIntegrand2D<>, ChIntegrand3D<> {
    void Evaluate(double& r, double x) override { r = std::cos(x) + x*x*x; }
    void Evaluate(double& r, double x, double y) override { r = std::exp(x - 2*y) + x*y; }
    void Evaluate(double& r, double x, double y, double z) override {
        r = std::cos(2*x + y - z) + x*y*z;
    }
};

int main(int argc, char**) {
    if (argc>1) {
        ChQuadrature::GetStaticTables()->PrintTables();
        ChQuadratureTables(4,7).PrintTables();
        ChQuadratureTables(12,16).PrintTables();
        return 0;
    }
    std::cerr << std::setprecision(17);
    Scalar f;
    double r = 0;
    for (int n : {1,2,3,4,5,6,7,8,9,10,12,16}) {
        ChQuadrature::Integrate1D<double>(r, f, -0.5, 1.5, n);
        std::cerr << "1," << n << "," << r << "\n";
        ChQuadrature::Integrate2D<double>(r, f, -0.5, 1.5, 1.0, 0.25, n);
        std::cerr << "2," << n << "," << r << "\n";
        ChQuadrature::Integrate3D<double>(r, f, -0.5, 1.5, 1.0, 0.25, 0.5, 2.0, n);
        std::cerr << "3," << n << "," << r << "\n";
        if (n <= 5) {
            ChQuadrature::Integrate2Dtriangle<double>(r, f, n);
            std::cerr << "4," << n << "," << r << "\n";
            ChQuadrature::Integrate3Dtetrahedron<double>(r, f, n);
            std::cerr << "5," << n << "," << r << "\n";
        }
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/quadrature.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/quadrature"
"$out/quadrature" > "$out/tables.txt" 2> "$out/cpp.csv"
# Preserve the exact C++ whitespace as unsigned bytes, one row per report. A program built for Windows ends its lines with CR LF, so the CR is dropped.
"$out/quadrature" tables > "$out/reports.txt"
python3 - "$out" <<'PYTHON'
import pathlib,sys
folder=pathlib.Path(sys.argv[1])
with (folder/"core-quadrature-report.csv").open("w") as f:
    reports=(folder/"reports.txt").read_bytes().replace(b"\r\n",b"\n").split(b"PrintTables: ")[1:]
    assert len(reports)==3
    for part in reports:
        print(*(b"PrintTables: "+part),sep=",",file=f)
PYTHON
