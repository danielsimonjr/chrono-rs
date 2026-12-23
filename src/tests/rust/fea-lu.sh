#!/usr/bin/env bash
# Usage: bash src/tests/rust/fea-lu.sh BUILD OUT (shared Chrono_core)
# LU_factor and LU_solve of ChUtilsFEA.h on fixed-size matrices of orders 2, 3, 4 and 6: a matrix that needs pivoting,
# a singular matrix with a zero column (the pivot becomes 1e-20), a matrix with a zero row (LU_factor returns false),
# a diagonally dominant matrix (no pivoting), a 6x6 matrix of mixed signs and scales, right-hand sides with
# leading zeros (LU_solve skips them), a 2x2 matrix whose pivot cancels to exactly zero, an almost singular 2x2
# matrix and a 3x3 matrix with rows scaled by 1e10 and 1e-10.
# Headerless OUT/fea-lu.csv, one row per (matrix, right-hand side): case, order N, returned flag, pivoting flag,
# the N*N factors row-major, the N pivots, the N right-hand side values, the N solution values (rows of a matrix
# with a zero row stop after the flags).
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/fea-lu.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
# ChUtilsFEA.h:24 includes chrono/core/ChMatrixNM.h, which no longer exists; ChMatrixNM is declared in ChMatrix.h.
# The shim header stands in for it.
mkdir -p "$tmp/shim/chrono/core"
printf '#include "chrono/core/ChMatrix.h"\n' > "$tmp/shim/chrono/core/ChMatrixNM.h"
cat > "$tmp/lu.cpp" <<'CPP'
#include <cmath>
#include <iomanip>
#include <iostream>
#include <vector>
#include "chrono/core/ChMatrix.h"
// The signatures of LU_factor and LU_solve use ChMatrixNM<T, N, 1>, a row-major column vector that Eigen rejects
// (static assertion INVALID_MATRIX_TEMPLATE_PARAMETERS), so the templates cannot be instantiated as written. The
// macro gives the header column vectors in column-major storage and leaves the algorithms unchanged.
template <typename T, int M, int N>
using ChMatrixNMfixed = Eigen::Matrix<T, M, N, N == 1 ? Eigen::ColMajor : Eigen::RowMajor>;
#define ChMatrixNM ChMatrixNMfixed
#include "chrono/fea/ChUtilsFEA.h"

using namespace chrono;
using namespace chrono::fea;

template <int N>
void Case(int id, const std::vector<double>& a, const std::vector<std::vector<double>>& rhs) {
    ChMatrixNM<double, N, N> A;
    for (int i = 0; i < N; i++)
        for (int j = 0; j < N; j++)
            A(i, j) = a[N * i + j];
    ChMatrixNM<int, N, 1> indx;
    indx.setZero();
    bool pivoting = false;
    bool ok = LU_factor<N>(A, indx, pivoting);
    for (const auto& r : rhs) {
        std::cout << id << ',' << N << ',' << ok << ',' << pivoting;
        if (ok) {
            for (int i = 0; i < N * N; i++)
                std::cout << ',' << A(i / N, i % N);
            for (int i = 0; i < N; i++)
                std::cout << ',' << indx(i);
            ChMatrixNM<double, N, 1> b;
            for (int i = 0; i < N; i++) {
                b(i) = r[i];
                std::cout << ',' << r[i];
            }
            LU_solve<N>(A, indx, b);
            for (int i = 0; i < N; i++)
                std::cout << ',' << b(i);
        }
        std::cout << '\n';
        if (!ok)
            break;
    }
}

int main() {
    std::cout << std::setprecision(17);
    std::vector<std::vector<double>> r3{{3, 2, 4}, {0, 0, 1}, {0, -2, 0}, {0, 0, 0}};
    Case<3>(0, {0, 2, 1, 1, 1, 0, 3, 0, 1}, r3);
    Case<3>(1, {1, 0, 2, 1, 0, 3, -1, 0, 1}, r3);
    Case<3>(2, {1, 2, 3, 0, 0, 0, 4, 5, 6}, r3);
    std::vector<std::vector<double>> r4{{1, -1, 2, 0.5}, {0, 0, 0, 7}, {0, 3, 0, 0}};
    Case<4>(3, {10, 1, -2, 0.5, 1, 12, 3, -1, -2, 3, 15, 2, 0.5, -1, 2, 9}, r4);
    Case<4>(4, {1e-8, 3, -2, 1, 2e3, -1, 0.5, 4, -0.25, 7, 1e-3, -6, 5, 5, 5, 5.0000001}, r4);
    std::vector<double> a6(36);
    for (int k = 0; k < 36; k++)
        a6[k] = std::sin(1.3 * k + 0.7) * std::pow(10.0, (k % 5) - 2);
    Case<6>(5, a6, {{1, 2, 3, 4, 5, 6}, {0, 0, 0, -1, 0, 2}, {0, 0, 0, 0, 0, 1e-9}});
    // 1 + 1e-16 rounds to 1: the second pivot cancels to exactly zero and becomes 1e-20.
    Case<2>(6, {1, 1, 1, 1 + 1e-16}, {{2, 2}, {1, 0}});
    // Almost singular, with a pivot of about 1e-12 that stays.
    Case<2>(7, {1, 1, 1, 1 + 1e-12}, {{2, 2 + 1e-12}, {1, 0}});
    // Rows scaled by 1e10, 1e-10 and 1: the implicit row scaling picks the pivots of the unscaled matrix.
    Case<3>(8, {1e10, 2e10, -1e10, 3e-10, 1e-10, 2e-10, 1, 0, 4}, r3);
}
CPP
"$compiler" -std=c++17 -O2 -I"$tmp/shim" -I"$root/src" -I"$build" -I"$eigen" ${CPATH:+-I"$CPATH"} "$tmp/lu.cpp" \
    -L"$build/lib" -lChrono_core -Wl,-rpath,"$build/lib" -o "$tmp/lu"
"$tmp/lu" > "$out/fea-lu.csv"
