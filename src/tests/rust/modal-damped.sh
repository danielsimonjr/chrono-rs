#!/usr/bin/env bash
# Usage: modal-damped.sh BUILD OUT. Each row: case, system id, scale constraints, positions only, tolerance, the requests
# (count, angular frequency), the system, then the modes of ChGeneralizedEigenSolverKrylovSchur::SolveQuadratic:
# count (-1 if Chrono rejects the request), eigenvalues (re, im), natural frequencies, damped frequencies and damping
# ratios (ChGeneralizedEigenSolver static helpers), and eigenvectors (re, im) [u; lambda u; mu] in the original coordinates.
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
using namespace chrono;
using Requests = std::list<std::pair<int, double>>;

void run(int id, int sys, bool scale, bool positions_only, double tolerance, const Requests& requests) {
    const ModalSystem s = modal_system(sys);
    ChGeneralizedEigenSolverKrylovSchur solver;
    solver.SetTolerance(tolerance);
    ChMatrixDynamic<std::complex<double>> V;
    ChVectorDynamic<std::complex<double>> L;
    std::cout << id << ',' << sys << ',' << scale << ',' << positions_only << ',' << tolerance << ',' << requests.size();
    for (const auto& r : requests)
        std::cout << ',' << r.first << ',' << r.second;
    emit_system(s);
    int count = -1;  // -1 marks a request that Chrono rejects with an exception
    try {
        count = solver.SolveQuadratic(s.M, s.R, s.K, s.Cq, V, L, requests, scale, positions_only);
    } catch (const std::runtime_error& e) {
        std::cerr << "case " << id << ": " << e.what() << std::endl;
        std::cout << ',' << count << '\n';
        return;
    }
    std::cout << ',' << count;
    for (int i = 0; i < count; i++)
        std::cout << ',' << L(i).real() << ',' << L(i).imag();
    ChVectorDynamic<double> natural, damped, ratios;
    ChGeneralizedEigenSolver::GetNaturalFrequencies(L, natural);
    ChGeneralizedEigenSolver::GetDampedFrequencies(L, damped);
    ChGeneralizedEigenSolver::GetDampingRatios(L, ratios);
    for (int i = 0; i < count; i++)
        std::cout << ',' << natural(i) << ',' << damped(i) << ',' << ratios(i);
    for (int i = 0; i < count; i++) {
        std::cout << ',' << V.rows();
        for (int j = 0; j < V.rows(); j++)
            std::cout << ',' << V(j, i).real() << ',' << V(j, i).imag();
    }
    std::cout << '\n';
}

int main() {
    std::cout << std::setprecision(17);
    int id = 0;
    run(id++, 0, true, false, 1e-10, {{5, 0.0}});
    run(id++, 0, true, false, 1e-10, {{4, 1.0}});
    run(id++, 0, true, true, 1e-10, {{3, 0.25}});
    run(id++, 1, false, false, 1e-10, {{4, 0.5}});
    run(id++, 2, true, true, 1e-10, {{6, 0.0}, {3, 800.0}});
    run(id++, 3, true, false, 1e-10, {{4, 0.3}});
    run(id++, 4, true, true, 1e-10, {{6, 0.0}});
    run(id++, 5, true, false, 1e-10, {{5, 2.0}});
    run(id++, 6, true, false, 1e-10, {{4, 1.5}});
    run(id++, 7, true, false, 1e-6, {{4, 0.2}});
    run(id++, 8, true, false, 1e-10, {{4, 0.5}});
    run(id++, 9, true, true, 1e-10, {{6, 0.05}, {3, 0.5}});
    run(id++, 10, true, false, 1e-10, {{7, 0.0}});
    run(id++, 11, true, true, 1e-10, {{6, 0.3}});
    run(id++, 12, true, false, 1e-10, {{5, 0.4}});
    run(id++, 0, true, true, 1e-10, {{3, 0.3}, {3, 0.5}, {2, 0.0}});
}
CPP
"${CXX:-$compiler}" -std=c++17 -O1 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$here" -I"$root/src" -I"$build" -isystem "$eigen" "$out/main.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/modal-damped"
"$out/modal-damped" > "$out/cpp.csv"
