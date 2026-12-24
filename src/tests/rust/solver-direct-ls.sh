#!/usr/bin/env bash
set -euo pipefail
# Usage: bash solver-direct-ls.sh BUILD OUT
# ChDirectSolverLS with ChSolverSparseLU and ChSolverSparseQR,
# ChDirectSolverLScomplex with its LU and QR, the queries of ChSolver, and
# the debugging checks of ChIterativeSolver.
# wave(i, s) = ((7 i + 3 s) mod 11 - 5) / 8.
# Problem p: variables i = 0..2 with 3 coordinates j, diagonal mass
# 1 + i + 0.5 j and force wave(j, i + 2); a KRM block on variables 0 and 1
# (0, 1 and 2 for p = 4) with 2 + 0.1 r on the diagonal and
# 0.1 wave(r + c, 1) + (c > r ? 0.05 : 0) elsewhere; 4 rows r (5 for p = 1)
# between variables r mod 3 and (r + 1) mod 3 with Jacobians wave(j, r) and
# wave(j, r + 5), right-hand side 0.1 wave(r, 3) and compliance 1e-3 for
# r = 1. In p = 2 row 3 repeats row 2; in p = 3 its right-hand side is 0.2
# larger; in p = 5 its Jacobians and right-hand side are zero.
# Sequences: SEQ holds the solver (0 LU, 1 QR), lock, learner, permutation,
# conditioning factor and sparsity estimate of each.
# Lines of solver-direct-ls.csv, by their first field:
#  1: sequence, step, problem, analyze flag, Setup result, setup calls,
#     solve calls, matrix size, stored entries, size and entries of the last
#     analysis, then after a good Setup: the Solve result, x, A x, and the
#     states and multipliers of the descriptor.
#  2: SetupCurrent and SolveCurrent on the matrix of problem 0 and
#     b_i = 0.1 (i + 1): solver, analyze flag, Setup result, setup calls,
#     solve calls, size and entries of the last analysis, x.
#  3: ChSolver::Type, IsIterative, IsDirect, AsIterative, AsDirect,
#     SolveRequiresMatrix.
#  4: CheckSolution of problem p with x_i = 0.1 (i + 1): p, the norm with
#     the matrix, the norm with the product.
#  5: complex solver (0 LU, 1 QR), case, Setup result, then after a good
#     Setup the Solve result, x and A x as (real, imaginary) pairs. The
#     5 x 5 matrix has 3 + 0.2 i + (0.5 - 0.1 i) I on the diagonal and
#     wave(r + 2 c, 1) + wave(r + c, 4) I where (r + c) mod 3 = 1; case 1
#     repeats column 1 in column 3, case 2 clears row and column 3.
#     b_i = wave(i, 2) + wave(i, 7) I.
#  6: the count of ChSolver::Type values.
# solver-direct-ls.txt: sections "@@ name" with the text that the solvers
# print (without the timer lines, the residual cut off), the files of
# EnableWrite and WriteMatrices, the type names and ComputationInfoString.
# solver-direct-ls-{0,1}.json: archives of a default LU and a changed QR.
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
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <sstream>
#include <vector>
#include "chrono/serialization/ChArchiveJSON.h"
#include "chrono/solver/ChConstraintTwoGeneric.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono/solver/ChDirectSolverLScomplex.h"
#include "chrono/solver/ChIterativeSolverLS.h"
#include "chrono/solver/ChKRMBlock.h"
#include "chrono/solver/ChSolverADMM.h"
#include "chrono/solver/ChSolverAPGD.h"
#include "chrono/solver/ChSolverBB.h"
#include "chrono/solver/ChSolverPJacobi.h"
#include "chrono/solver/ChSolverPSOR.h"
#include "chrono/solver/ChSystemDescriptor.h"
#include "chrono/solver/ChVariablesGenericDiagonalMass.h"
using namespace chrono;
double wave(int i, int s) { return ((7 * i + 3 * s) % 11 - 5) / 8.; }

struct Problem {
    std::vector<std::unique_ptr<ChVariablesGenericDiagonalMass>> vars;
    ChKRMBlock block;
    std::vector<std::unique_ptr<ChConstraintTwoGeneric>> rows;
    ChSystemDescriptor d;
    explicit Problem(int p) {
        for (int i = 0; i < 3; ++i) {
            vars.push_back(std::make_unique<ChVariablesGenericDiagonalMass>(3));
            for (int j = 0; j < 3; ++j) {
                vars[i]->GetMassDiagonal()(j) = 1 + i + 0.5 * j;
                vars[i]->Force()(j) = wave(j, i + 2);
                vars[i]->State()(j) = 0;
            }
        }
        std::vector<ChVariables*> on{vars[0].get(), vars[1].get()};
        if (p == 4) on.push_back(vars[2].get());
        block.SetVariables(on);
        auto& K = block.GetMatrix();
        for (int r = 0; r < K.rows(); ++r)
            for (int c = 0; c < K.cols(); ++c)
                K(r, c) = r == c ? 2 + 0.1 * r : 0.1 * wave(r + c, 1) + (c > r ? 0.05 : 0);
        for (int r = 0; r < (p == 1 ? 5 : 4); ++r) {
            const bool copy = r == 3 && (p == 2 || p == 3), clear = r == 3 && p == 5;
            const int s = copy ? 2 : r;
            rows.push_back(std::make_unique<ChConstraintTwoGeneric>(vars[s % 3].get(), vars[(s + 1) % 3].get()));
            for (int j = 0; j < 3; ++j) {
                rows[r]->Get_Cq_a()(j) = clear ? 0 : wave(j, s);
                rows[r]->Get_Cq_b()(j) = clear ? 0 : wave(j, s + 5);
            }
            rows[r]->SetRightHandSide(clear ? 0 : 0.1 * wave(s, 3) + (copy && p == 3 ? 0.2 : 0));
            rows[r]->SetComplianceTerm(r == 1 ? 1e-3 : 0);
        }
        d.BeginInsertion();
        for (auto& v : vars) d.InsertVariables(v.get());
        d.InsertKRMBlock(&block);
        for (auto& r : rows) d.InsertConstraint(r.get());
        d.EndInsertion();
    }
};

template <class S>
struct Open : S {
    int dim() { return this->m_analyzed_dim; }
    int nnz() { return this->m_analyzed_nnz; }
};
struct Capture {
    std::stringstream text;
    std::streambuf *a, *b;
    Capture() : a(std::cout.rdbuf(text.rdbuf())), b(std::cerr.rdbuf(text.rdbuf())) {}
    ~Capture() { std::cout.rdbuf(a); std::cerr.rdbuf(b); }
};
std::ofstream csv, txt;
void section(const std::string& name, std::istream& text) {
    txt << "@@ " << name << "\n";
    for (std::string line; std::getline(text, line);) {
        if (line.find("timer") != std::string::npos) continue;
        auto cut = line.find("|residual| = ");
        txt << (cut == std::string::npos ? line : line.substr(0, cut + 13)) << "\n";
    }
}
void file(const std::string& name, const std::string& path) {
    std::ifstream in(path);
    section(name, in);
}
template <class V>
void emit(const V& v) { for (int i = 0; i < v.size(); ++i) csv << "," << v(i); }

struct Config { int kind; bool lock, learner, perm; double factor, sparsity; };
const Config SEQ[] = {{0, 0, 1, 0, 1, 0.9}, {0, 1, 1, 0, 1, 0.9}, {0, 0, 0, 1, 0.5, 0.75}, {0, 1, 0, 0, 1, 0.5},
                      {1, 0, 1, 0, 1, 0.9}, {1, 1, 0, 0, 0.25, 0}};
const std::vector<std::pair<int, bool>> STEPS{{0, 1}, {0, 0}, {4, 0}, {0, 0}, {1, 0}, {0, 1}, {4, 1}, {0, 0}, {5, 1}, {0, 0}, {2, 1}, {3, 0}, {0, 1}};

template <class S>
void sequence(int s, const Config& c) {
    Open<S> solver;
    solver.LockSparsityPattern(c.lock);
    solver.UseSparsityPatternLearner(c.learner);
    solver.UsePermutationVector(c.perm);
    solver.SetConditioningFactor(c.factor);
    solver.SetSparsityEstimate(c.sparsity);
    solver.SetVerbose(true);
    for (int k = 0; k < int(STEPS.size()); ++k) {
        auto [p, analyze] = STEPS[k];
        if (c.kind == 0 && (p == 2 || p == 3)) continue;
        if (k == 6) solver.ForceSparsityPatternUpdate();
        Problem problem(p);
        bool ok, solved = false;
        {
            Capture capture;
            ok = solver.Setup(problem.d, analyze);
            if (ok) solved = solver.Solve(problem.d) != 0;
            section("log " + std::to_string(s) + " " + std::to_string(k), capture.text);
        }
        csv << 1 << "," << s << "," << k << "," << p << "," << analyze << "," << ok << "," << solver.GetNumSetupCalls() << ","
            << solver.GetNumSolveCalls() << "," << solver.GetMatrix().rows() << "," << solver.GetMatrix().nonZeros() << ","
            << solver.dim() << "," << solver.nnz();
        if (ok) {
            csv << "," << solved;
            emit(solver.x());
            ChVectorDynamic<> y = solver.A() * solver.x();
            emit(y);
            for (auto& v : problem.vars) emit(v->State());
            for (auto& r : problem.rows) csv << "," << r->GetLagrangeMultiplier();
        }
        csv << "\n";
    }
    solver.ResetTimers();
    if (solver.GetTimeSetup_Assembly() + solver.GetTimeSetup_SolverCall() + solver.GetTimeSolve_Assembly() + solver.GetTimeSolve_SolverCall() != 0)
        throw std::runtime_error("timers");
}

template <class S>
void current(int kind) {
    Problem problem(0);
    Open<S> solver;
    solver.SetVerbose(true);
    problem.d.BuildSystemMatrix(&solver.A(), nullptr);
    solver.b().resize(13);
    for (int i = 0; i < 13; ++i) solver.b()(i) = 0.1 * (i + 1);
    for (bool analyze : {false, false, true}) {
        bool ok;
        {
            Capture capture;
            ok = solver.SetupCurrent(analyze);
            solver.SolveCurrent();
            section("current " + std::to_string(kind) + " " + std::to_string(solver.GetNumSetupCalls() - 1), capture.text);
        }
        csv << 2 << "," << kind << "," << analyze << "," << ok << "," << solver.GetNumSetupCalls() << "," << solver.GetNumSolveCalls() << "," << solver.dim() << "," << solver.nnz();
        emit(solver.x());
        csv << "\n";
    }
}

void query(ChSolver& s) {
    csv << 3 << "," << int(s.GetType()) << "," << s.IsIterative() << "," << s.IsDirect() << "," << (s.AsIterative() != nullptr) << ","
        << (s.AsDirect() != nullptr) << "," << s.SolveRequiresMatrix() << "\n";
}

struct Check : ChSolverMINRES {
    using ChIterativeSolver::CheckSolution;
    using ChIterativeSolver::WriteMatrices;
};

template <class S>
void complex(int kind, int c) {
    using C = std::complex<double>;
    S solver;
    solver.verbose = true;
    const int n = 5;
    ChMatrixDynamic<C> M(n, n);
    M.setZero();
    for (int r = 0; r < n; ++r)
        for (int k = 0; k < n; ++k)
            if (r == k) M(r, k) = C(3 + 0.2 * r, 0.5 - 0.1 * r);
            else if ((r + k) % 3 == 1) M(r, k) = C(wave(r + 2 * k, 1), wave(r + k, 4));
    if (c == 1) M.col(3) = M.col(1).eval();
    if (c == 2) { M.col(3).setZero(); M.row(3).setZero(); }
    solver.A().resize(n, n);
    for (int r = 0; r < n; ++r)
        for (int k = 0; k < n; ++k)
            if (M(r, k) != C(0, 0)) solver.A().insert(r, k) = M(r, k);
    ChVectorDynamic<C> b(n);
    for (int i = 0; i < n; ++i) b(i) = C(wave(i, 2), wave(i, 7));
    bool ok, solved = false;
    {
        Capture capture;
        ok = solver.Setup();
        if (ok) solved = solver.Solve(b) != 0;
        section("complex " + std::to_string(kind) + " " + std::to_string(c), capture.text);
    }
    csv << 5 << "," << kind << "," << c << "," << ok;
    if (ok) {
        csv << "," << solved;
        for (int i = 0; i < n; ++i) csv << "," << solver.x()(i).real() << "," << solver.x()(i).imag();
        ChVectorDynamic<C> y = M * solver.x();
        for (int i = 0; i < n; ++i) csv << "," << y(i).real() << "," << y(i).imag();
    }
    csv << "\n";
}

template <class S>
void archive(const std::string& path, bool change) {
    S solver;
    if (change) {
        solver.LockSparsityPattern(true);
        solver.UseSparsityPatternLearner(false);
        solver.UsePermutationVector(true);
        solver.LeverageRhsSparsity(true);
        solver.SetVerbose(true);
    }
    std::string text;
    {
        std::ofstream stream(path);
        ChArchiveOutJSON out(stream);
        out << CHNVP(solver);
    }
    // The compiled reader accepts its own record.
    std::ifstream stream(path);
    ChArchiveInJSON in(stream);
    in >> CHNVP(solver);
}

int main(int, char** argv) {
    const std::string out = argv[1], tmp = argv[2];
    csv.open(out + "/solver-direct-ls.csv");
    csv << std::setprecision(17);
    txt.open(out + "/solver-direct-ls.txt");
    for (int s = 0; s < 6; ++s) {
        if (SEQ[s].kind == 0) sequence<ChSolverSparseLU>(s, SEQ[s]);
        else sequence<ChSolverSparseQR>(s, SEQ[s]);
    }
    current<ChSolverSparseLU>(0);
    current<ChSolverSparseQR>(1);
    ChSolverPSOR psor; ChSolverPJacobi jacobi; ChSolverBB bb; ChSolverAPGD apgd; ChSolverADMM admm;
    ChSolverSparseLU lu; ChSolverSparseQR qr; ChSolverGMRES gmres; ChSolverMINRES minres; ChSolverBiCGSTAB bicgstab;
    for (ChSolver* s : std::vector<ChSolver*>{&psor, &jacobi, &bb, &apgd, &admm, &lu, &qr, &gmres, &minres, &bicgstab}) query(*s);
    {
        std::stringstream names;
        for (int t = 0; t <= int(ChSolver::Type::CUSTOM); ++t) names << ChSolver::GetTypeAsString(ChSolver::Type(t)) << "\n";
        csv << 6 << "," << int(ChSolver::Type::CUSTOM) + 1 << "\n";
        section("types", names);
        std::stringstream info;
        for (auto i : {Eigen::Success, Eigen::NumericalIssue, Eigen::NoConvergence, Eigen::InvalidInput})
            info << ChDirectSolverLS::ComputationInfoString(i) << "\n";
        section("info", info);
    }
    for (int p : {0, 1, 4}) {
        Problem problem(p);
        Check check;
        const int n = problem.d.CountActiveVariables() + problem.d.CountActiveConstraints();
        ChVectorDynamic<> x(n);
        for (int i = 0; i < n; ++i) x(i) = 0.1 * (i + 1);
        std::string text;
        double norm;
        {
            Capture capture;
            capture.text << std::setprecision(17);
            norm = check.CheckSolution(problem.d, x);
            text = capture.text.str();
        }
        csv << 4 << "," << p << "," << norm << "," << std::stod(text.substr(text.rfind(':') + 1)) << "\n";
        if (p == 0) check.WriteMatrices(problem.d, true);
    }
    for (std::string f : {"Z1", "Z2", "rhs1", "rhs2"}) file(f, f + ".dat");
    {
        Problem problem(0);
        ChSolverSparseLU solver;
        solver.EnableWrite(true, "7", tmp);
        solver.Setup(problem.d, true);
        solver.Solve(problem.d);
        for (std::string f : {"A", "F", "b", "x"}) file("LS " + f, tmp + "/LS_7_" + f + ".dat");
    }
    for (int c = 0; c < 3; ++c) complex<ChSolverSparseComplexLU>(0, c);
    for (int c = 0; c < 3; ++c) complex<ChSolverSparseComplexQR>(1, c);
    archive<ChSolverSparseLU>(out + "/solver-direct-ls-0.json", false);
    archive<ChSolverSparseQR>(out + "/solver-direct-ls-1.json", true);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O2 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/main.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/check"
(cd "$tmp" && ./check "$out" "$tmp")
sed -i 's/[[:blank:]]*$//' "$out"/solver-direct-ls-*.json
