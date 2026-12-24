#!/usr/bin/env bash
set -euo pipefail
# Usage: bash solver-eigen.sh BUILD OUT
# The shared part of the generalized eigenvalue solvers: the pencils of
# ChGeneralizedEigenSolverBase, its residuals and SolveEigenProblem, the
# operators and counters of ChKrylovSchurEig, and the queries of
# ChModalProblem and ChRigidBodyModes. S is a system of modal-problems.h.
# Matrices are counted triplet lists without explicit zeros; complex values
# are (real, imaginary) pairs. Lines, by their first field:
#  0: S, then n, m, M, R, K, Cq.
#  1: S, scale flag, scaling, A and B of BuildUndampedSystem.
#  2: S, scale flag, scaling, A and B of BuildDampedSystem.
#  3: S, GetMaxResidual of the undamped pencil, of (K, M, Cq) and of
#     (K, R, M, Cq) for 3 trial modes: lambda_j = (-0.4 (j + 1), 0.3 j) and
#     entry i of vector j (cos(0.7 i + j), sin(0.3 i j)).
#  4: solver (0 Krylov-Schur, 1 Lanczos), S, scale flag, positions only, the
#     count of requests and the requests (count, angular frequency) of the
#     default SolveUndamped, then the modes: count (-1 when it throws),
#     eigenvalues, size of the vectors, vectors.
#  5: solver, S, damped flag, uniquify, clip, the count of requests, the
#     requests (count, shift) of SolveEigenProblem, then the modes as in 4.
#  6: S, sigma, then y of ShiftInvertOperator on the unscaled undamped pencil
#     for x_i = (cos(0.7 i), sin(0.3 i)), y of ConstrainedShiftInvertOperator
#     for the first n of them, its multipliers for lambda = (-0.2, 0.1) and
#     the same u, then y and the multipliers of QuadraticShiftInvertOperator
#     with g = 1.5 for the first 2 n (multipliers: the first n), then the
#     positions and multipliers of ConstrainedSystem for the terms
#     sigma M + 2 K and the right-hand side x.
#  7: S, sigma, count of requested eigenvalues, subspace, left-out rigid-body
#     modes, iteration limit; the results of ChKrylovSchurEig on the
#     ConstrainedShiftInvertOperator from the start vector of line 6 with
#     tolerance 1e-8: converged, GetNumConverged, GetNumIterations,
#     GetNumMissed, GetCompleteMagnitude (-1 for infinity), eigenvalues.
#  8: S, scale flag, GetNumCoordinates, GetNumConstraints, GetNumMasses,
#     GetFrequencyLimit, the scaled M, K, Cq and Scale(R), then IsFactorized
#     before Factorize(0.3), after it for 0.3 and for 0.4, GetShift, and
#     IsFactorized(0.3) after ClearFactorization.
#  9: S, GetNumModes, GetFirstElasticFrequency, GetRoundingError, the count of
#     frequencies and the frequencies, then for w2 = 0, the square of the first
#     elastic frequency and 0.37: w2, GetShiftDistance, GetShift; then the shift
#     of the problem after Find.
# 10: the defaults and changed values of GetTolerance, GetMaxIterations and
#     IsVerbose, then the four times after a solve as flags (nonzero).
# 11: solver, 4 eigenvalues, their GetNaturalFrequencies.
# solver-eigen.txt: the last part of the text of a verbose SolveUndamped, from
# "modes found" on, for the solver and S in the section name.
build=$(realpath "${1:?Chrono_core build directory}")
mkdir -p "${2:?output directory}"
out=$(realpath "$2")
here=$(cd "$(dirname "$0")" && pwd)
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
cat > "$tmp/main.cpp" <<'CPP'
#include <fstream>
#include <sstream>
#include "modal-problems.h"
#include "chrono/solver/ChGeneralizedEigenSolver.h"
#include "chrono/solver/ChGeneralizedEigenSolverSym.h"
#include "chrono/solver/ChKrylovSchurEig.h"
#include "chrono/solver/ChModalProblem.h"
#include "chrono/solver/ChRigidBodyModes.h"
using namespace chrono;
using Cplx = std::complex<double>;
using KS = ChGeneralizedEigenSolverKrylovSchur;
using LZ = ChGeneralizedEigenSolverLanczos;
using Requests = std::list<std::pair<int, double>>;

void sparse(const ChSparseMatrix& A) {
    ChSparseMatrix B = A.pruned(1.0, 0.0);
    emit_sparse(B);
}
void put(Cplx z) { std::cout << ',' << z.real() << ',' << z.imag(); }
template <class V>
void complex_vector(const V& v) { for (int i = 0; i < v.size(); i++) put(Cplx(v(i))); }
ChVectorDynamic<Cplx> trial(int n) {
    ChVectorDynamic<Cplx> x(n);
    for (int i = 0; i < n; i++) x(i) = Cplx(std::cos(0.7 * i), std::sin(0.3 * i));
    return x;
}
// The solvers print the failure of a factorization.
struct Silence {
    std::stringstream text;
    std::streambuf *a, *b;
    Silence() : a(std::cout.rdbuf(text.rdbuf())), b(std::cerr.rdbuf(text.rdbuf())) {}
    ~Silence() { std::cout.rdbuf(a); std::cerr.rdbuf(b); }
};
template <class M, class L>
void modes(int count, const M& V, const L& l) {
    std::cout << ',' << count;
    for (int i = 0; i < count; i++) put(l(i));
    std::cout << ',' << (count > 0 ? int(V.rows()) : 0);
    for (int i = 0; i < count; i++) complex_vector(V.col(i));
}

template <class Solver, class Default>
void undamped(int id, int s, bool scale, bool positions, const Requests& requests) {
    const ModalSystem p = modal_system(s);
    Solver solver;
    solver.SetTolerance(1e-10);
    ChMatrixDynamic<typename Solver::ScalarType> V;
    ChVectorDynamic<typename Solver::ScalarType> l;
    std::cout << 4 << ',' << id << ',' << s << ',' << scale << ',' << positions << ',' << requests.size();
    for (auto& r : requests) std::cout << ',' << r.first << ',' << r.second;
    int count = -1;
    try {
        Silence silence;
        count = solver.Default::SolveUndamped(p.M, p.K, p.Cq, V, l, requests, scale, positions);
    } catch (const std::exception&) {
    }
    modes(count, V, l);
    std::cout << '\n';
}

template <class Solver>
void problem(int id, int s, bool damped, bool uniquify, int clip, const std::list<std::pair<int, Cplx>>& requests) {
    const ModalSystem p = modal_system(s);
    ChSparseMatrix A, B;
    if (damped) Solver::BuildDampedSystem(p.M, p.R, p.K, p.Cq, A, B, false);
    else Solver::BuildUndampedSystem(p.M, p.K, p.Cq, A, B, false);
    std::list<std::pair<int, typename Solver::ScalarType>> typed;
    std::cout << 5 << ',' << id << ',' << s << ',' << damped << ',' << uniquify << ',' << clip << ',' << requests.size();
    for (auto& r : requests) {
        std::cout << ',' << r.first;
        put(r.second);
        if constexpr (std::is_same_v<typename Solver::ScalarType, double>) typed.push_back({r.first, r.second.real()});
        else typed.push_back(r);
    }
    Solver solver;
    solver.SetTolerance(1e-10);
    ChMatrixDynamic<typename Solver::ScalarType> V;
    ChVectorDynamic<typename Solver::ScalarType> l;
    int count = -1;
    try {
        Silence silence;
        count = SolveEigenProblem(solver, A, B, V, l, typed, uniquify, clip);
    } catch (const std::exception&) {
    }
    modes(count, V, l);
    std::cout << '\n';
}

template <class Solver>
void verbose(std::ofstream& txt, int id, int s, const Requests& requests) {
    const ModalSystem p = modal_system(s);
    Solver solver;
    solver.SetTolerance(1e-10);
    solver.SetVerbose(true);
    ChMatrixDynamic<typename Solver::ScalarType> V;
    ChVectorDynamic<typename Solver::ScalarType> l;
    std::stringstream text;
    std::cout << std::setprecision(6);
    auto* old = std::cout.rdbuf(text.rdbuf());
    solver.SolveUndamped(p.M, p.K, p.Cq, V, l, requests, true, true);
    std::cout.rdbuf(old);
    std::cout << std::setprecision(17);
    std::string all = text.str();
    size_t at = all.find(" modes found");
    at = all.rfind('\n', at);
    txt << "@@ " << id << ' ' << s << '\n' << all.substr(at + 1);
}

int main(int, char** argv) {
    std::cout << std::setprecision(17);
    for (int s : {0, 1, 3, 5, 7, 8, 10, 11}) {
        const ModalSystem p = modal_system(s);
        std::cout << 0 << ',' << s << ',' << p.M.rows() << ',' << p.Cq.rows();
        sparse(p.M); sparse(p.R); sparse(p.K); sparse(p.Cq);
        std::cout << '\n';
    }
    for (int s : {1, 3, 5}) {
        const ModalSystem p = modal_system(s);
        const int n = p.M.rows(), m = p.Cq.rows();
        for (bool scale : {false, true}) {
            ChSparseMatrix A, B;
            double f = KS::BuildUndampedSystem(p.M, p.K, p.Cq, A, B, scale);
            std::cout << 1 << ',' << s << ',' << scale << ',' << f; sparse(A); sparse(B); std::cout << '\n';
            f = KS::BuildDampedSystem(p.M, p.R, p.K, p.Cq, A, B, scale);
            std::cout << 2 << ',' << s << ',' << scale << ',' << f; sparse(A); sparse(B); std::cout << '\n';
        }
        ChSparseMatrix A, B;
        KS::BuildUndampedSystem(p.M, p.K, p.Cq, A, B, true);
        ChMatrixDynamic<Cplx> X(2 * n + m, 3);
        ChVectorDynamic<Cplx> l(3);
        for (int j = 0; j < 3; j++) {
            l(j) = Cplx(-0.4 * (j + 1), 0.3 * j);
            for (int i = 0; i < X.rows(); i++) X(i, j) = Cplx(std::cos(0.7 * i + j), std::sin(0.3 * i * j));
        }
        ChMatrixDynamic<Cplx> Y = X.topRows(n + m);
        std::cout << 3 << ',' << s << ',' << KS::GetMaxResidual(A, B, Y, l) << ',' << KS::GetMaxResidual(p.K, p.M, p.Cq, Y, l) << ','
                  << KS::GetMaxResidual(p.K, p.R, p.M, p.Cq, X, l) << '\n';
    }
    const Requests two{{3, 0.5}, {3, 0.9}}, one{{4, 0.3}};
    for (int s : {1, 3, 8, 11}) {
        undamped<KS, ChGeneralizedEigenSolver>(0, s, true, false, one);
        undamped<LZ, ChGeneralizedEigenSolverSym>(1, s, false, false, one);
        undamped<KS, ChGeneralizedEigenSolver>(0, s, false, true, two);
        undamped<LZ, ChGeneralizedEigenSolverSym>(1, s, true, true, two);
    }
    problem<KS>(0, 1, true, true, 0, {{3, {0, 0.5}}, {3, {0, 0.8}}});
    problem<KS>(0, 1, true, true, 9, {{2, {0, 0.5}}, {2, {0, -0.5}}});
    problem<KS>(0, 1, true, false, 0, {{3, {0, 0.5}}});
    problem<KS>(0, 5, true, true, 18, {{4, {0, 2}}, {4, {0, 3}}});
    problem<KS>(0, 1, false, false, 9, {{4, {-0.5, 0}}});
    problem<KS>(0, 1, false, false, 0, {{3, {-0.5, 0}}, {3, {-0.7, 0}}});
    problem<LZ>(1, 1, false, false, 9, {{4, {-0.5, 0}}});
    problem<LZ>(1, 11, false, true, 0, {{4, {-0.5, 0}}, {4, {-0.9, 0}}});
    problem<LZ>(1, 11, false, true, 0, {});
    for (int s : {1, 3, 5}) {
        const ModalSystem p = modal_system(s);
        const int n = p.M.rows(), m = p.Cq.rows();
        const Cplx sigma(-0.31, 0.2), lambda(-0.2, 0.1);
        auto lu = [] { return chrono_types::make_shared<ChSolverSparseComplexLU>(); };
        std::cout << 6 << ',' << s;
        put(sigma);
        ChSparseMatrix A, B;
        KS::BuildUndampedSystem(p.M, p.K, p.Cq, A, B, false);
        ChVectorDynamic<Cplx> x = trial(n + m), y(n + m);
        ChKrylovSchurEig::ShiftInvertOperator generic(A, B, sigma, lu());
        generic.Apply(x, y);
        complex_vector(y);
        ChVectorDynamic<Cplx> u = x.head(n);
        y.resize(n);
        ChKrylovSchurEig::ConstrainedShiftInvertOperator linear(p.M, p.K, p.Cq, sigma, lu());
        linear.Apply(u, y);
        complex_vector(y);
        complex_vector(linear.GetMultipliers(lambda, u));
        ChVectorDynamic<Cplx> state = trial(2 * n);
        y.resize(2 * n);
        ChKrylovSchurEig::QuadraticShiftInvertOperator quadratic(p.M, p.R, p.K, p.Cq, sigma, 1.5, lu());
        quadratic.Apply(state, y);
        complex_vector(y);
        complex_vector(quadratic.GetMultipliers(lambda, u));
        ChKrylovSchurEig::ConstrainedSystem system({{sigma, &p.M}, {2.0, &p.K}}, p.Cq, lu());
        system.Solve(u);
        complex_vector(system.GetPositions());
        complex_vector(system.GetMultipliers());
        std::cout << '\n';
    }
    auto krylov = [](int s, Cplx sigma, int count, int subspace, bool rigid, int limit) {
        const ModalSystem p = modal_system(s);
        const int n = p.M.rows();
        ChKrylovSchurEig::ConstrainedShiftInvertOperator op(p.M, p.K, p.Cq, sigma, chrono_types::make_shared<ChSolverSparseComplexLU>());
        ChKrylovSchurEig eig;
        eig.SetTolerance(1e-8);
        eig.SetMaxIterations(limit);
        if (rigid) {
            ChRigidBodyModes modes;
            modes.Find(p.M, p.K, p.Cq);
            eig.SetInvariantSubspace(modes.GetModes().cast<Cplx>());
        }
        ChMatrixDynamic<Cplx> V;
        ChVectorDynamic<Cplx> l;
        const bool ok = eig.Solve(op, trial(n), count, subspace, V, l);
        const double complete = eig.GetCompleteMagnitude();
        std::cout << 7 << ',' << s;
        put(sigma);
        std::cout << ',' << count << ',' << subspace << ',' << rigid << ',' << limit << ',' << ok << ',' << eig.GetNumConverged() << ',' << eig.GetNumIterations() << ','
                  << eig.GetNumMissed() << ',' << (std::isfinite(complete) ? complete : -1);
        complex_vector(l);
        std::cout << '\n';
    };
    krylov(0, {-0.3, 0.1}, 3, 8, false, 500);
    krylov(0, {-0.3, 0.1}, 3, 8, true, 500);
    krylov(1, {-0.3, 0.1}, 4, 7, false, 500);
    krylov(10, {-0.6, 0.1}, 5, 12, false, 500);
    krylov(10, {-0.6, 0.1}, 5, 12, false, 1);
    krylov(11, {-0.6, 0.1}, 4, 9, false, 500);
    for (int s : {1, 3, 7, 8}) {
        const ModalSystem p = modal_system(s);
        for (bool scale : {false, true}) {
            ChModalProblem q(p.M, p.K, p.Cq, scale);
            std::cout << 8 << ',' << s << ',' << scale << ',' << q.GetNumCoordinates() << ',' << q.GetNumConstraints() << ',' << q.GetNumMasses() << ',' << q.GetFrequencyLimit();
            sparse(q.GetMassMatrix()); sparse(q.GetStiffnessMatrix()); sparse(q.GetConstraintJacobian()); sparse(q.Scale(p.R));
            std::cout << ',' << q.IsFactorized(0.3);
            q.Factorize(0.3);
            std::cout << ',' << q.IsFactorized(0.3) << ',' << q.IsFactorized(0.4) << ',' << q.GetShift();
            q.ClearFactorization();
            std::cout << ',' << q.IsFactorized(0.3) << '\n';
        }
    }
    for (int s : {0, 1, 3, 7, 10}) {
        const ModalSystem p = modal_system(s);
        ChModalProblem q(p.M, p.K, p.Cq, true);
        ChRigidBodyModes r;
        r.Find(q);
        const double w = r.GetFirstElasticFrequency();
        std::cout << 9 << ',' << s << ',' << r.GetNumModes() << ',' << w << ',' << r.GetRoundingError() << ',' << r.GetFrequencies().size();
        for (double f : r.GetFrequencies()) std::cout << ',' << f;
        for (double w2 : {0., w * w, 0.37}) std::cout << ',' << w2 << ',' << r.GetShiftDistance(w2) << ',' << r.GetShift(w2);
        std::cout << ',' << q.GetShift() << '\n';
    }
    {
        KS solver;
        std::cout << 10 << ',' << solver.GetTolerance() << ',' << solver.GetMaxIterations() << ',' << solver.IsVerbose();
        solver.SetTolerance(1e-9);
        solver.SetMaxIterations(77);
        std::cout << ',' << solver.GetTolerance() << ',' << solver.GetMaxIterations();
        const ModalSystem p = modal_system(1);
        ChMatrixDynamic<Cplx> V;
        ChVectorDynamic<Cplx> l;
        solver.SolveUndamped(p.M, p.K, p.Cq, V, l, one);
        solver.ChGeneralizedEigenSolver::SolveUndamped(p.M, p.K, p.Cq, V, l, one);
        std::cout << ',' << (solver.GetTimeMatrixAssembly() > 0) << ',' << (solver.GetTimeEigenSetup() > 0) << ',' << (solver.GetTimeEigenSolver() > 0) << ','
                  << (solver.GetTimeSolutionPostProcessing() > 0) << '\n';
    }
    {
        ChVectorDynamic<Cplx> l(4);
        l << Cplx(-0.01, 0.4), Cplx(-3, 0), Cplx(0, 0), Cplx(-0.2, -5);
        ChVectorDynamic<> r = l.real(), f;
        ChGeneralizedEigenSolver::GetNaturalFrequencies(l, f);
        std::cout << "11,0";
        complex_vector(l);
        for (int i = 0; i < 4; i++) std::cout << ',' << f(i);
        std::cout << "\n11,1";
        ChGeneralizedEigenSolverSym::GetNaturalFrequencies(r, f);
        complex_vector(r);
        for (int i = 0; i < 4; i++) std::cout << ',' << f(i);
        std::cout << '\n';
    }
    std::ofstream txt(argv[1]);
    verbose<KS>(txt, 0, 1, two);
    verbose<LZ>(txt, 1, 1, two);
    verbose<LZ>(txt, 1, 3, one);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O1 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$here" -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/main.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/check"
"$tmp/check" "$out/solver-eigen.txt" > "$out/solver-eigen.csv"
