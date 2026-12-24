#!/usr/bin/env bash
# Usage: bash core-sparsity.sh BUILD OUT. Rows: case, pass, rows, columns, nnz,
# row offsets, column indices, values, product against [1,2,...,columns].
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/sparsity.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <list>
#include <vector>
#include "chrono/core/ChSparsityPatternLearner.h"

using namespace chrono;
struct Entry { int row, col; double value; };

void run(int id, int rows, int cols, const std::vector<Entry>& entries) {
    ChSparsityPatternLearner learner(rows, cols);
    for (auto e : entries)
        learner.SetElement(e.row, e.col, e.value);
    ChSparseMatrix matrix;
    learner.Apply(matrix);
    // Apply reserves the structure. Populate the reserved entries before
    // compression so Eigen records actual row counts, including zeros.
    for (auto e : entries)
        matrix.SetElement(e.row, e.col, 0.);
    matrix.makeCompressed();
    for (int pass = 0; pass < 3; ++pass) {
        matrix.setZeroValues();
        for (auto e : entries)
            matrix.SetElement(e.row, e.col, e.value * (pass + 1), pass == 2);
        ChVectorDynamic<> x(cols);
        for (int i = 0; i < cols; ++i)
            x(i) = i + 1;
        ChVectorDynamic<> y = matrix * x;
        std::cout << id << ',' << pass << ',' << rows << ',' << cols << ',' << matrix.nonZeros();
        for (int i = 0; i <= rows; ++i)
            std::cout << ',' << matrix.outerIndexPtr()[i];
        for (int i = 0; i < matrix.nonZeros(); ++i)
            std::cout << ',' << matrix.innerIndexPtr()[i];
        for (int i = 0; i < matrix.nonZeros(); ++i)
            std::cout << ',' << matrix.valuePtr()[i];
        for (int i = 0; i < rows; ++i)
            std::cout << ',' << y(i);
        std::cout << '\n';
    }
}

int main() {
    std::cout << std::setprecision(17);
    run(0, 4, 5, {{2,4,2.5},{0,3,-2},{0,0,4},{2,1,0},{0,3,2},{3,0,1}});
    // Three axial springs with the first end grounded.
    run(1, 3, 3, {{2,2,8},{2,1,-8},{1,2,-8},{1,1,8},{1,1,4},
                  {1,0,-4},{0,1,-4},{0,0,4},{0,0,2}});
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/sparsity.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/sparsity"
"$out/sparsity" > "$out/cpp.csv"
