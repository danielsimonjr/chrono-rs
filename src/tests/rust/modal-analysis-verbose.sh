#!/usr/bin/env bash
# Usage: bash modal-analysis-verbose.sh BUILD OUT
# What ChModalAnalysisUndamped and ChModalAnalysisDamped with verbose = true print with a
# ChGeneralizedEigenSolverKrylovSchur, in modal-analysis-verbose.txt. The system is a chain of six masses 1 + i / 4 kg
# between springs of 100 (1 + i / 8) N/m, the first one from the ground (i from 0). Each case starts with a line
# "case: ID TIMES GUARD": TIMES has 1 for each of GetTimeMatrixAssembly, GetTimeEigenSolver and
# GetTimeSolutionPostProcessing that is positive, and GUARD is IsVerbose of the eigensolver before, during (1 if it printed)
# and after the solve. Cases: 0 undamped, spans {2, 0.5} and {2, 3} Hz; 1 the same without the spring to the ground, so
# that there is a rigid-body mode, and with masses 1 and 4 tied by a constraint row; 2 damped with R = 0.004 K, one span
# {3, 1}; 3 as 0 and not verbose with a verbose eigensolver; 4 as 0 and not verbose.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/modal-analysis-verbose.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <iostream>
#include <sstream>
#include "chrono/physics/ChModalAnalysisDamped.h"
#include "chrono/physics/ChModalAnalysisUndamped.h"
#include "chrono/solver/ChGeneralizedEigenSolver.h"
using namespace chrono;
using Solver = ChGeneralizedEigenSolverKrylovSchur;
int main() {
    const int n = 6;
    for (int id = 0; id < 5; id++) {
        ChSparseMatrix M(n, n), K(n, n), R(n, n), Cq(id == 1 ? 1 : 0, n);
        for (int i = 0; i < n; i++) {
            M.coeffRef(i, i) = 1 + i / 4.;
            const double k = 100 * (1 + i / 8.);
            if (i > 0) {
                K.coeffRef(i - 1, i - 1) += k;
                K.coeffRef(i, i - 1) -= k;
                K.coeffRef(i - 1, i) -= k;
            }
            if (i > 0 || id != 1)
                K.coeffRef(i, i) += k;
        }
        R = 0.004 * K;
        if (id == 1) {
            Cq.coeffRef(0, 1) = 1;
            Cq.coeffRef(0, 4) = -1;
        }
        for (auto m : {&M, &K, &R, &Cq})
            m->makeCompressed();
        auto solver = chrono_types::make_shared<Solver>();
        solver->SetVerbose(id == 3);
        const bool before = solver->IsVerbose(), verbose = id < 3;
        ChMatrixDynamic<std::complex<double>> vectors;
        ChVectorDynamic<std::complex<double>> values;
        ChVectorDynamic<> freq, ratios;
        std::ostringstream text;
        auto old = std::cout.rdbuf(text.rdbuf());
        double times[3];
        auto read = [&](const ChModalAnalysis& a) {
            times[0] = a.GetTimeMatrixAssembly();
            times[1] = a.GetTimeEigenSolver();
            times[2] = a.GetTimeSolutionPostProcessing();
        };
        if (id == 2) {
            ChModalAnalysisDamped analysis(std::vector<ChModalAnalysis::ChFreqSpan>{{3, 1.}}, true, verbose, solver);
            analysis.Solve(K, R, M, Cq, vectors, values, freq, ratios);
            read(analysis);
        } else {
            ChModalAnalysisUndamped<Solver> analysis(std::vector<ChModalAnalysis::ChFreqSpan>{{2, .5}, {2, 3.}}, true, verbose, solver);
            analysis.Solve(K, M, Cq, vectors, values, freq);
            read(analysis);
        }
        std::cout.rdbuf(old);
        std::cout << "case: " << id << ' ' << (times[0] > 0) << (times[1] > 0) << (times[2] > 0) << ' ' << before
                  << !text.str().empty() << solver->IsVerbose() << '\n'
                  << text.str();
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O2 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$build" -isystem "$eigen" \
    "$tmp/reference.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/modal-analysis-verbose.txt"
