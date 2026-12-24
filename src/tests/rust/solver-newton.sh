#!/usr/bin/env bash
set -euo pipefail
# Usage: bash solver-newton.sh BUILD OUT
# ChNonlinearSolver on polynomial systems p of n equations:
#  0 (n = 2): x^2 + y^2 - 4, x y - 1.
#  1 (n = 3): x^3 + y - 3, y^3 + z - 5, z^3 + x - 7 + 0.5 x y z.
#  2 (n = 6): (3 - 2 x_i) x_i - x_(i-1) - 2 x_(i+1) + 1, with x = 0 outside.
# Lines, by their first field:
#  0: p, step, x, the Jacobian of JacobianCompute by rows.
#  1: p, analytic Jacobian flag, iteration limit, tolerance, start x, the
#     return value of NewtonRaphson, x.
build=$(realpath "${1:?Chrono_core build directory}")
mkdir -p "${2:?output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
cat > "$tmp/main.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include "chrono/solver/ChNlsolver.h"
using namespace chrono;
int problem;
void f(ChVectorRef x, ChVectorRef r, void*) {
    if (problem == 0) { r(0) = x(0) * x(0) + x(1) * x(1) - 4; r(1) = x(0) * x(1) - 1; }
    else if (problem == 1) {
        r(0) = x(0) * x(0) * x(0) + x(1) - 3;
        r(1) = x(1) * x(1) * x(1) + x(2) - 5;
        r(2) = x(2) * x(2) * x(2) + x(0) - 7 + 0.5 * x(0) * x(1) * x(2);
    } else for (int i = 0; i < 6; i++)
        r(i) = (3 - 2 * x(i)) * x(i) - (i > 0 ? x(i - 1) : 0) - 2 * (i < 5 ? x(i + 1) : 0) + 1;
}
void jac(ChVectorRef x, ChMatrixRef J, void*) {
    J.setZero();
    if (problem == 0) J << 2 * x(0), 2 * x(1), x(1), x(0);
    else if (problem == 1) J << 3 * x(0) * x(0), 1, 0, 0, 3 * x(1) * x(1), 1, 1 + 0.5 * x(1) * x(2), 0.5 * x(0) * x(2), 3 * x(2) * x(2) + 0.5 * x(0) * x(1);
    else for (int i = 0; i < 6; i++) { J(i, i) = 3 - 4 * x(i); if (i > 0) J(i, i - 1) = -1; if (i < 5) J(i, i + 1) = -2; }
}
template <class V> void put(const V& v) { for (int i = 0; i < v.rows(); i++) for (int j = 0; j < v.cols(); j++) std::cout << ',' << v(i, j); }
int main() {
    std::cout << std::setprecision(17);
    for (problem = 0; problem < 3; problem++) {
        const int n = problem == 0 ? 2 : problem == 1 ? 3 : 6;
        ChVectorDynamic<> start(n);
        for (int i = 0; i < n; i++) start(i) = problem == 2 ? -1 : 2 - 0.6 * i;
        for (double step : {1e-6, 0.}) {
            ChVectorDynamic<> x = start, r(n);
            ChMatrixDynamic<> J(n, n);
            f(x, r, nullptr);
            ChNonlinearSolver::JacobianCompute(f, x, r, nullptr, J, step);
            std::cout << 0 << ',' << problem << ',' << step; put(x); put(J); std::cout << '\n';
        }
        for (bool analytic : {false, true})
            for (auto [limit, tolerance] : std::vector<std::pair<int, double>>{{20, 1e-12}, {2, 1e-12}, {0, 1e-12}, {20, 1e-2}}) {
                ChVectorDynamic<> x = start;
                const double r = ChNonlinearSolver::NewtonRaphson(f, analytic ? jac : nullptr, x, nullptr, limit, tolerance);
                std::cout << 1 << ',' << problem << ',' << analytic << ',' << limit << ',' << tolerance; put(start); std::cout << ',' << r; put(x); std::cout << '\n';
            }
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O2 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/main.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/check"
"$tmp/check" > "$out/solver-newton.csv"
