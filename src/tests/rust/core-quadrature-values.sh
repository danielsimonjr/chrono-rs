#!/usr/bin/env bash
# Usage: bash src/tests/rust/core-quadrature-values.sh BUILD OUT [WASM]
# values.csv: domain (1 line, 2 box2, 3 box3, 4 triangle, 5 tetrahedron),
# order, callbacks, six row-major matrix entries. points.csv: domain, order,
# zero-based row, x, y, z, weight (normalized for simplices).
set -euo pipefail
build=$(realpath "${1:?Provide a Chrono_core shared build}")
mkdir -p "${2:?Provide an output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/values.cpp" <<'CPP'
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <numeric>
#include "chrono/core/ChQuadrature.h"

using namespace chrono;
using Matrix = ChMatrixNM<double, 2, 3>;

struct Sample : ChIntegrand1D<Matrix>, ChIntegrand2D<Matrix>, ChIntegrand3D<Matrix> {
    int calls = 0;
    void Evaluate(Matrix& r, double x) override { Evaluate(r, x, 0, 0); }
    void Evaluate(Matrix& r, double x, double y) override { Evaluate(r, x, y, 0); }
    void Evaluate(Matrix& r, double x, double y, double z) override {
        // The final component is sensitive to traversal order.
        r << 1, x, y, z, std::exp(-x*x-y*y-z*z) + x*y*z, (calls++ % 17 - 8) * (x + 2*y - z);
    }
};

int main() {
    std::ofstream values("values.csv"), points("points.csv");
    values << std::setprecision(17);
    points << std::setprecision(17);
    const auto& tri = *ChQuadrature::GetStaticTablesTriangle();
    const auto& tet = *ChQuadrature::GetStaticTablesTetrahedron();
    ChQuadratureTables generated(11, 20);
    for (int n = 1; n <= 20; ++n) {
        const auto& line = n <= 10 ? *ChQuadrature::GetStaticTables() : generated;
        int j = n <= 10 ? n-1 : n-11;
        for (int i = 0; i < n; ++i)
            points << "1," << n << ',' << i << ',' << line.Lroots[j][i] << ",0,0," << line.Weight[j][i] << '\n';
        if (n <= 5) {
            for (size_t i = 0; i < tri.Weight[n-1].size(); ++i)
                points << "4," << n << ',' << i << ',' << tri.LrootsU[n-1][i] << ',' << tri.LrootsV[n-1][i]
                       << ",0," << tri.Weight[n-1][i] << '\n';
            for (size_t i = 0; i < tet.Weight[n-1].size(); ++i)
                points << "5," << n << ',' << i << ',' << tet.LrootsU[n-1][i] << ',' << tet.LrootsV[n-1][i]
                       << ',' << tet.LrootsW[n-1][i] << ',' << tet.Weight[n-1][i] << '\n';
        }
        for (int kind = 1; kind <= (n <= 5 ? 5 : 3); ++kind) {
            Sample f;
            Matrix result = Matrix::Zero();
            switch (kind) {
                case 1: ChQuadrature::Integrate1D<Matrix>(result, f, -0.75, 1.25, n); break;
                case 2: ChQuadrature::Integrate2D<Matrix>(result, f, -0.75, 1.25, 0.5, -1., n); break;
                case 3: ChQuadrature::Integrate3D<Matrix>(result, f, -0.75, 1.25, 0.5, -1., -0.25, 1., n); break;
                case 4: ChQuadrature::Integrate2Dtriangle<Matrix>(result, f, n); break;
                case 5: ChQuadrature::Integrate3Dtetrahedron<Matrix>(result, f, n); break;
            }
            if (!result.allFinite()) return 1;
            values << kind << ',' << n << ',' << f.calls;
            for (int i = 0; i < result.size(); ++i) values << ',' << result.data()[i];
            values << '\n';
        }
    }
    // Report ill-conditioning of the original monomial expansion at high
    // orders separately. The exact constant moment on [-1,1] is always 2.
    for (int n : {24, 32, 48, 64}) {
        ChQuadratureTables rule(n, n);
        const auto& w = rule.Weight[0];
        std::cerr << "C++ order " << n << " constant integral " << std::setprecision(17)
                  << std::accumulate(w.begin(), w.end(), 0.) << '\n';
    }
    return !(values && points);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/values.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/values"
# Integrate* writes debug tables to stdout above order 10.
(cd "$out" && ./values > tables.txt)
if [[ -n ${3:-} ]]; then
    node "$(dirname "$0")/../../../rust/tests/core_quadrature_values.mjs" "$3" "$out"
fi
