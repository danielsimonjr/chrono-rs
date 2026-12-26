#!/usr/bin/env bash
# Usage: bash pardiso-complex.sh BUILD OUT MKL_INCLUDE MKL_LIB (as pardiso-direct.sh)
# The REAL ChSolverComplexPardisoMKL with Intel oneMKL. Each row of pardiso-complex.csv is one call after a new Setup of the
# same solver object: case, size n, entries m, result of Setup, m x (row, column, real, imaginary), right side (n x 2),
# result of Solve, solution (n x 2). Cases: 0 diagonally strong, 1 the same pattern with other values, 2 zeros on the
# diagonal, 3 complex symmetric, 4 Hermitian, 5 values from 1e-6 to 1e6, 6 one unknown.
set -euo pipefail
build=$(realpath "${1:?Chrono_core build directory}")
mkdir -p "${2:?output directory}"
out=$(realpath "$2")
inc=${3:-${MKL_INCLUDE:?path to directory containing mkl.h}}
lib=$(realpath "${4:-${MKL_LIB:?path to Intel LP64 MKL libraries}}")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(cd "$(dirname "$0")/../../.." && pwd)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/pardiso-complex.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/main.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <random>
#include "chrono_pardisomkl/ChSolverPardisoMKL.h"
using namespace chrono;
using C = std::complex<double>;
static std::mt19937 engine(11);
static double random(double a, double b) { return a + (b - a) * (engine() / 4294967296.0); }
static C number() {
    double re = random(-1, 1);
    return C(re, random(-1, 1));
}
int main() {
    std::cout << std::setprecision(17);
    ChSolverComplexPardisoMKL solver(1);
    std::vector<std::pair<int, int>> pattern;
    for (int c = 0; c < 7; c++) {
        const int n = c == 6 ? 1 : c < 2 ? 12 : 9;
        if (c != 1) {
            pattern.clear();
            for (int i = 0; i < n; i++)
                for (int j = 0; j < n; j++)
                    if (c == 2 ? j == (i + 1) % n || (i != j && random(0, 1) < 0.25) : i == j || (random(0, 1) < 0.25 && (c < 3 || c == 5 || i < j))) pattern.push_back({i, j});
        }
        ChComplexSparseMatrix a(n, n);
        for (auto [i, j] : pattern) {
            C v = number();
            if (i == j) v += c == 4 ? C(4, -v.imag()) : C(3, 2);
            if (c == 5) v *= std::pow(10.0, i % 7 * 2 - 6);
            a.coeffRef(i, j) = v;
            if ((c == 3 || c == 4) && i != j) a.coeffRef(j, i) = c == 3 ? v : std::conj(v);
        }
        a.makeCompressed();
        solver.A() = a;
        bool setup = solver.Setup();
        std::cout << c << ',' << n << ',' << a.nonZeros() << ',' << setup;
        for (int r = 0; r < n; r++)
            for (ChComplexSparseMatrix::InnerIterator e(a, r); e; ++e)
                std::cout << ',' << e.row() << ',' << e.col() << ',' << e.value().real() << ',' << e.value().imag();
        ChVectorDynamic<C> b(n);
        for (int i = 0; i < n; i++) b[i] = number();
        for (int i = 0; i < n; i++) std::cout << ',' << b[i].real() << ',' << b[i].imag();
        std::cout << ',' << solver.Solve(b);
        for (int i = 0; i < n; i++) std::cout << ',' << solver.x()[i].real() << ',' << solver.x()[i].imag();
        std::cout << '\n';
        // The backward error, as in pardiso-direct.sh.
        if ((a * solver.x() - b).norm() > 1e-14 * (a.norm() * solver.x().norm() + b.norm())) throw std::runtime_error("residual");
    }
}
CPP
export LD_LIBRARY_PATH="$lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
"${CXX:-$compiler}" -std=c++17 -DNDEBUG -O0 -w -DCH_API_COMPILE_PARDISOMKL -DEIGEN_USE_MKL_ALL -DMKL_LP64 \
    -I"$root/src" -I"$build" -isystem "$eigen" -isystem "$inc" "$tmp/main.cpp" "$root/src/chrono_pardisomkl/ChSolverPardisoMKL.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -L"$lib" -Wl,--no-as-needed -lmkl_intel_lp64 -lmkl_sequential \
    -lmkl_core -lpthread -lm -ldl -o "$tmp/complex"
MKL_NUM_THREADS=1 "$tmp/complex" > "$out/pardiso-complex.csv"
