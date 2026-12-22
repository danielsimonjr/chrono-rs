#!/usr/bin/env bash
# Usage: modal-generic.sh BUILD OUT. Generic problems A x = lambda B x solved by
# ChGeneralizedEigenSolverKrylovSchur::Solve and ChGeneralizedEigenSolverLanczos::Solve.
# Each row: case, solver (0 Krylov-Schur, 1 Lanczos), sort flag, requested modes, shift (re, im),
# tolerance, n, A and B as counted triplet lists, then the count of modes (-1 when Chrono throws),
# the eigenvalues (re, im) and the eigenvectors (n values re, im each).
set -euo pipefail
build=$(realpath "${1:?Provide a Chrono_core shared build directory}")
mkdir -p "${2:?Provide an output directory}"
out=$(realpath "$2")
here=$(cd "$(dirname "$0")" && pwd)
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/main.cpp" <<'CPP'
#include "modal-problems.h"
#include "chrono/solver/ChGeneralizedEigenSolver.h"
#include "chrono/solver/ChGeneralizedEigenSolverSym.h"
using namespace chrono;
using Cplx = std::complex<double>;

// Problem kinds built from a test system: 0 A = K, B = M; 1 the constrained pencil
// A = [-K, -Cq'; -Cq, 0], B = [M, 0; 0, 0]; 2 the state space of the damped system
// A = [0, I; -K - 2 I, -R], B = [I, 0; 0, M], grounded so that no eigenvalue is defective; 3 A = K plus a skew-symmetric gyroscopic part, B = M.
void pencil(int sys, int kind, ChSparseMatrix& A, ChSparseMatrix& B) {
    const ModalSystem s = modal_system(sys);
    const int n = s.M.rows(), m = s.Cq.rows();
    std::vector<Eigen::Triplet<double>> a, b;
    auto add = [](std::vector<Eigen::Triplet<double>>& t, const ChSparseMatrix& X, int r, int c, double f) {
        for (int i = 0; i < X.outerSize(); i++)
            for (ChSparseMatrix::InnerIterator it(X, i); it; ++it)
                t.emplace_back(it.row() + r, it.col() + c, f * it.value());
    };
    int size = n;
    if (kind == 0 || kind == 3) {
        add(a, s.K, 0, 0, 1);
        add(b, s.M, 0, 0, 1);
        if (kind == 3)
            for (int i = 0; i + 1 < n; i++) {
                a.emplace_back(i, i + 1, 0.3);
                a.emplace_back(i + 1, i, -0.3);
            }
    } else if (kind == 1) {
        size = n + m;
        add(a, s.K, 0, 0, -1);
        add(a, s.Cq.transpose(), 0, n, -1);
        add(a, s.Cq, n, 0, -1);
        add(b, s.M, 0, 0, 1);
    } else {
        size = 2 * n;
        for (int i = 0; i < n; i++) {
            a.emplace_back(i, n + i, 1);
            a.emplace_back(n + i, i, -2);
            b.emplace_back(i, i, 1);
        }
        add(a, s.K, n, 0, -1);
        add(a, s.R, n, n, -1);
        add(b, s.M, n, n, 1);
    }
    A.resize(size, size);
    B.resize(size, size);
    A.setFromTriplets(a.begin(), a.end());
    B.setFromTriplets(b.begin(), b.end());
    A.makeCompressed();
    B.makeCompressed();
}

template <class Solver>
void run(int id, int solver_id, int sys, int kind, bool sort, int num_modes, Cplx shift, double tolerance) {
    ChSparseMatrix A, B;
    pencil(sys, kind, A, B);
    Solver solver;
    solver.SetTolerance(tolerance);
    solver.SetSortRitzPairs(sort);
    std::cout << id << ',' << solver_id << ',' << sort << ',' << num_modes << ',' << shift.real() << ',' << shift.imag() << ',' << tolerance << ',' << A.rows();
    emit_sparse(A);
    emit_sparse(B);
    ChMatrixDynamic<typename Solver::ScalarType> V;
    ChVectorDynamic<typename Solver::ScalarType> L;
    int count = -1;
    try {
        if constexpr (std::is_same_v<typename Solver::ScalarType, double>)
            count = solver.Solve(A, B, V, L, num_modes, shift.real());
        else
            count = solver.Solve(A, B, V, L, num_modes, shift);
    } catch (const std::exception& e) {
        std::cerr << "case " << id << ": " << e.what() << std::endl;
        std::cout << ",-1\n";
        return;
    }
    std::cout << ',' << count;
    for (int i = 0; i < count; i++)
        std::cout << ',' << Cplx(L(i)).real() << ',' << Cplx(L(i)).imag();
    for (int i = 0; i < count; i++)
        for (int j = 0; j < V.rows(); j++)
            std::cout << ',' << Cplx(V(j, i)).real() << ',' << Cplx(V(j, i)).imag();
    std::cout << '\n';
}

int main() {
    std::cout << std::setprecision(17);
    using KS = ChGeneralizedEigenSolverKrylovSchur;
    using LZ = ChGeneralizedEigenSolverLanczos;
    int id = 0;
    run<KS>(id++, 0, 0, 0, true, 4, {-0.1, 0}, 1e-10);
    run<KS>(id++, 0, 0, 0, true, 5, {0.5, 0}, 1e-10);
    run<KS>(id++, 0, 0, 0, true, 5, {0.5, 0}, 1e-6);
    run<KS>(id++, 0, 3, 1, true, 4, {-0.3, 0}, 1e-10);
    run<KS>(id++, 0, 7, 0, true, 4, {0.1, 0}, 1e-10);
    run<KS>(id++, 0, 0, 3, true, 4, {0.2, 0.5}, 1e-10);
    run<KS>(id++, 0, 5, 2, true, 6, {0, 2.5}, 1e-10);
    run<KS>(id++, 0, 0, 0, true, 20, {-0.1, 0}, 1e-10);
    run<KS>(id++, 0, 0, 0, true, 0, {-0.1, 0}, 1e-10);
    run<KS>(id++, 0, 2, 0, false, 6, {1e5, 0}, 1e-10);
    run<LZ>(id++, 1, 0, 0, true, 4, {-0.1, 0}, 1e-10);
    run<LZ>(id++, 1, 0, 0, true, 5, {0.5, 0}, 1e-6);
    run<LZ>(id++, 1, 3, 1, true, 4, {-0.3, 0}, 1e-10);
    run<LZ>(id++, 1, 7, 0, true, 4, {0.1, 0}, 1e-10);
    run<LZ>(id++, 1, 1, 0, true, 20, {-0.1, 0}, 1e-10);
    run<LZ>(id++, 1, 0, 0, true, 0, {-0.1, 0}, 1e-10);
    run<LZ>(id++, 1, 2, 0, false, 6, {1e5, 0}, 1e-10);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O1 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$here" -I"$root/src" -I"$build" -isystem "$eigen" "$out/main.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/modal-generic"
"$out/modal-generic" > "$out/modal-generic.csv"
