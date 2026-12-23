#!/usr/bin/env bash
# Usage: bash modal-analysis-hz.sh BUILD OUT
# ChModalAnalysisUndamped<ChGeneralizedEigenSolverKrylovSchur> on a real assembly: three bodies on a fixed ground, six
# stiff ChLinkTSDA springs, a ChLinkLockRevolute and a ChLinkLockSpherical. The spans are ChFreqSpan in Hz, {4, 0.5}
# and {3, 9}, which ChModalAnalysis::GetRequests turns into 2 pi freq for the eigensolver (ChModalAnalysis.cpp:31-36).
# Headerless cpp.csv: rows 0 K, 1 M and 2 Cq (code, rows, cols, then the dense matrix of ChModalAnalysis::LoadMatrices
# by rows), then 3, n, the eigenvalues as (re, im), and 4, n, the frequencies in Hz of Solve(assembly).
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/modal-analysis-hz.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChLinkLock.h"
#include "chrono/physics/ChLinkTSDA.h"
#include "chrono/physics/ChModalAnalysisUndamped.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/solver/ChGeneralizedEigenSolver.h"
#include <iomanip>
#include <iostream>
using namespace chrono;
using Solver = ChGeneralizedEigenSolverKrylovSchur;
struct Probe : ChModalAnalysisUndamped<Solver> {
    using ChModalAnalysisUndamped<Solver>::ChModalAnalysisUndamped;
    using ChModalAnalysisUndamped<Solver>::LoadMatrices;
};
int main() {
    std::cout << std::setprecision(17);
    ChSystemNSC sys;
    auto ground = chrono_types::make_shared<ChBody>();
    ground->SetFixed(true);
    sys.AddBody(ground);
    std::shared_ptr<ChBody> b[3];
    for (int i = 0; i < 3; i++) {
        b[i] = chrono_types::make_shared<ChBody>();
        b[i]->SetMass(1.0 + i);
        b[i]->SetInertiaXX({0.1 + 0.05 * i, 0.2, 0.3 - 0.05 * i});
        b[i]->SetPos({1.0 + i, 0.2 * i, -0.1 * i});
        sys.AddBody(b[i]);
    }
    auto spring = [&](std::shared_ptr<ChBody> p, std::shared_ptr<ChBody> q, ChVector3d pp, ChVector3d pq, double k) {
        auto s = chrono_types::make_shared<ChLinkTSDA>();
        s->Initialize(p, q, false, pp, pq);
        s->SetSpringCoefficient(k);
        s->IsStiff(true);
        sys.AddLink(s);
    };
    spring(ground, b[0], {0, 0, 0}, {1, 0.1, 0}, 1000);
    spring(ground, b[0], {1, 1, 0}, {1.1, 0, 0.1}, 800);
    spring(b[0], b[1], {1, 0, 0.1}, {2, 0.2, -0.1}, 1500);
    spring(b[1], b[2], {2, 0.3, -0.1}, {3, 0.4, -0.2}, 1200);
    spring(ground, b[2], {3, 1, 0}, {3.1, 0.4, -0.2}, 600);
    spring(ground, b[1], {2, -1, 0.5}, {2, 0.2, -0.1}, 900);
    auto rev = chrono_types::make_shared<ChLinkLockRevolute>();
    rev->Initialize(b[1], b[2], ChFrame<>({2.5, 0.3, -0.15}, QUNIT));
    sys.AddLink(rev);
    auto sph = chrono_types::make_shared<ChLinkLockSpherical>();
    sph->Initialize(ground, b[0], ChFrame<>({0.5, 0, 0}, QUNIT));
    sys.AddLink(sph);
    sys.Setup();
    sys.Update(UpdateFlags::UPDATE_ALL);
    // Spans in Hz, as ChFreqSpan: 4 modes about 0.5 Hz and 3 about 9 Hz.
    std::vector<ChModalAnalysis::ChFreqSpan> spans = {{4, 0.5}, {3, 9.0}};
    Probe analysis(spans, true, false);
    ChSparseMatrix K, M, Cq;
    analysis.LoadMatrices(sys.GetAssembly(), K, nullptr, M, Cq);
    auto dump = [](const char* name, const ChSparseMatrix& A) {
        std::cout << name << ',' << A.rows() << ',' << A.cols();
        for (int i = 0; i < A.rows(); i++)
            for (int j = 0; j < A.cols(); j++)
                std::cout << ',' << A.coeff(i, j);
        std::cout << '\n';
    };
    dump("0", K);
    dump("1", M);
    dump("2", Cq);
    ChMatrixDynamic<std::complex<double>> vecs;
    ChVectorDynamic<std::complex<double>> vals;
    ChVectorDynamic<double> freq;
    int n = analysis.Solve(sys.GetAssembly(), vecs, vals, freq);
    std::cout << "3," << n;
    for (int i = 0; i < n; i++)
        std::cout << ',' << vals(i).real() << ',' << vals(i).imag();
    std::cout << "\n4," << n;
    for (int i = 0; i < n; i++)
        std::cout << ',' << freq(i);
    std::cout << '\n';
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/cpp.csv"
