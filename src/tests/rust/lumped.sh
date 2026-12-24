#!/usr/bin/env bash
# Usage: bash lumped.sh BUILD OUT
# Requires a shared Chrono_core build and C++17. CSVs have no headers.
# lumped.csv: mass[6], applied RHS[6], acceleration[6]
# lumped-scalar.csv and lumped-psor.csv follow psor-scalar.csv and
# psor-contact.csv respectively. Only the masses and applied RHS change.
# lumped-history.csv: scalar then contact budgets, iterations and both histories.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/lumped.cpp" <<'CPP'
#include <string>
#include <cmath>
#include <iomanip>
#include <fstream>
#include <iostream>
#include <memory>
#include <stdexcept>
#include "chrono/solver/ChConstraintContactNormal.h"
#include "chrono/solver/ChConstraintTwoGeneric.h"
#include "chrono/solver/ChSolverLumped.h"
#include "chrono/solver/ChSolverLumpedPSOR.h"
#include "chrono/solver/ChSystemDescriptor.h"
#include "chrono/solver/ChVariablesGeneric.h"

using namespace chrono;
std::ofstream history;

// The variable mass blocks deliberately differ from the solver diagonal.
void insert(ChSystemDescriptor& sys, ChVariablesGeneric& var) {
    var.GetMass().setIdentity();
    var.GetInvMass().setIdentity();
    sys.InsertVariables(&var);
}

void direct() {
    ChVariablesGeneric a(3), b(3);
    ChSystemDescriptor sys;
    sys.BeginInsertion();
    insert(sys, a);
    insert(sys, b);
    sys.EndInsertion();
    ChSolverLumped solver;
    solver.diagonal_M.resize(6);
    solver.diagonal_M << 1.5, 3., 5., 2.5, 6., 7.;
    for (double scale : {1., 0., -.25, 1.125}) {
        a.Force() << -3.*scale, 2.*scale, -2.5*scale;
        b.Force() << 1.25*scale, -5.*scale, 1.75*scale;
        if (solver.Solve(sys) != 0.)
            throw std::runtime_error("Unexpected lumped residual");
        for (int k = 0; k < 6; ++k)
            std::cout << solver.diagonal_M(k) << ',';
        for (auto v : {&a, &b})
            for (int k = 0; k < 3; ++k)
                std::cout << v->Force()(k) << ',';
        for (int k = 0; k < 6; ++k) {
            auto& v = k < 3 ? a : b;
            const double x = v.State()(k % 3);
            if (x != v.Force()(k % 3) / solver.diagonal_M(k))
                throw std::runtime_error("Unexpected lumped acceleration");
            std::cout << x << (k == 5 ? '\n' : ',');
        }
    }
}

struct Case {
    double friction, cohesion, bias;
};

void solve(ChSystemDescriptor& sys, int budget, double omega, double sharpness, bool warm,
           double tolerance, const Case* test = nullptr) {
    ChSolverLumpedPSOR solver;
    solver.diagonal_M.resize(test ? 6 : 3);
    if (test)
        solver.diagonal_M << 1.5, 3., 5., 2.5, 6., 7.;
    else
        solver.diagonal_M << 1.5, 3., 5.;
    solver.SetMaxIterations(budget);
    solver.SetTolerance(tolerance);
    solver.SetOmega(omega);
    solver.SetSharpnessLambda(sharpness);
    solver.EnableWarmStart(warm);
    solver.SetRecordViolation(true);
    const double error = solver.Solve(sys);
    const int n = solver.GetIterations();
    if (n < 1 || n > budget || !std::isfinite(error) || error != solver.GetError() ||
        error != solver.GetViolationHistory().at(n-1))
        throw std::runtime_error("Unexpected lumped PSOR diagnostics");
    history << budget << ',' << n;
    for (double x : solver.GetViolationHistory())
        history << ',' << x;
    for (double x : solver.GetDeltalambdaHistory())
        history << ',' << x;
    history << '\n';
    std::cout << budget << ',' << omega << ',' << sharpness << ',' << warm << ',' << tolerance;
    if (test)
        std::cout << ',' << test->friction << ',' << test->cohesion << ',' << test->bias;
    std::cout << ',' << n << ',' << error << ',' << solver.GetDeltalambdaHistory().at(n-1);
    for (auto var : sys.GetVariables())
        for (int k = 0; k < var->State().size(); ++k)
            std::cout << ',' << var->State()(k);
    for (auto constraint : sys.GetConstraints())
        std::cout << ',' << constraint->GetLagrangeMultiplier();
    std::cout << '\n';
}

// The bilateral and unilateral rows from pjacobi.sh.
void scalar(int budget, double omega, double sharpness, bool warm, double tolerance) {
    ChVariablesGeneric a(1), b(1), c(1);
    ChSystemDescriptor sys;
    sys.BeginInsertion();
    insert(sys, a);
    insert(sys, b);
    insert(sys, c);
    a.Force()(0) = -3.;
    b.Force()(0) = 2.;
    c.Force()(0) = 5.;
    ChConstraintTwoGeneric ab(&a, &b), ac(&a, &c), bc(&b, &c);
    auto row = [&](ChConstraintTwoGeneric& r, bool unilateral, double bias, double cfm, double seed) {
        r.SetMode(unilateral ? ChConstraint::Mode::UNILATERAL : ChConstraint::Mode::LOCK);
        r.Get_Cq_a()(0) = 1.;
        r.Get_Cq_b()(0) = -1.;
        r.SetRightHandSide(bias);
        r.SetComplianceTerm(cfm);
        r.SetLagrangeMultiplier(seed);
        sys.InsertConstraint(&r);
    };
    row(ab, false, 0.25, 0.125, -0.25);
    row(ac, true, 2.5, 0.25, 0.125);
    row(bc, true, -0.75, 0.125, 0.5);
    sys.EndInsertion();
    solve(sys, budget, omega, sharpness, warm, tolerance);
}

// The joint and sliding cone from pjacobi-contact.sh.
void contact(Case test, int budget, double omega, double sharpness, bool warm, double tolerance) {
    ChVariablesGeneric a(3), b(3);
    ChConstraintTwoGeneric joint(&a, &b);
    ChConstraintContactNormal normal;
    ChConstraintContactTangential u, v;
    ChSystemDescriptor sys;
    sys.BeginInsertion();
    insert(sys, a);
    insert(sys, b);
    a.Force() << -3., 2., -2.5;
    b.Force() << 1.25, -5., 1.75;

    // Prefix bilateral row couples the normal and first tangent.
    joint.SetMode(ChConstraint::Mode::LOCK);
    joint.Get_Cq_a() << 1., 0., 0.;
    joint.Get_Cq_b() << 0., 1., 0.;
    joint.SetComplianceTerm(0.125);
    joint.SetRightHandSide(0.25);
    joint.SetLagrangeMultiplier(-0.25);
    sys.InsertConstraint(&joint);

    normal.SetTangentialConstraintU(&u);
    normal.SetTangentialConstraintV(&v);
    normal.SetFrictionCoefficient(test.friction);
    normal.SetCohesion(test.cohesion);
    auto row = [&](ChConstraintTwoTuples& r, int k, double cfm, double seed) {
        auto left = std::make_unique<ChConstraintTuple_1vars<3>>(&a);
        auto right = std::make_unique<ChConstraintTuple_1vars<3>>(&b);
        left->Cq1()(k) = 1.;
        right->Cq1()(k) = -1.;
        r.SetTuples(left.release(), right.release());  // constraint owns both tuples
        r.SetRightHandSide(k == 0 ? test.bias : 0.);
        r.SetComplianceTerm(cfm);
        r.SetLagrangeMultiplier(seed);
        r.SetValid(true);
        sys.InsertConstraint(&r);
    };
    row(normal, 0, 0.125, 0.5);
    row(u, 1, 0.25, -0.125);
    row(v, 2, 0.0625, 0.0625);
    sys.EndInsertion();

    solve(sys, budget, omega, sharpness, warm, tolerance, &test);
}

int main(int argc, char** argv) {
    std::cout << std::setprecision(17);
    if (argc > 2) {
        history.open(argv[2], std::ios::app);
        history << std::setprecision(17);
    }
    if (argc == 1) {
        direct();
    } else if (std::string(argv[1]) == "--scalar") {
        for (int n : {1, 2, 5, 20}) {
            scalar(n, 0.2, 1., false, 0.);
            scalar(n, 1., 1., false, 0.);
            scalar(n, 0.875, 0.625, false, 0.);
            scalar(n, 0.875, 0.625, true, 0.);
        }
        scalar(20, 1., 1., false, 2.25);
        scalar(20, 1., 1., false, 0.01);
    } else {
        for (Case test : {Case{0.5, 0., 0.}, Case{0.5, 0.375, 2.875},
                          Case{0., 0.25, 3.5}, Case{0.75, 0.125, 6.}}) {
            for (int n : {1, 2, 5, 20}) {
                contact(test, n, 0.2, 1., false, 0.);
                contact(test, n, 0.875, 0.625, true, 0.);
            }
            contact(test, 20, 0.875, 0.625, false, 0.01);
            contact(test, 20, 1., 1., false, 2.75);
        }
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/lumped.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/lumped"
"$out/lumped" > "$out/lumped.csv"
: > "$out/lumped-history.csv"
"$out/lumped" --scalar "$out/lumped-history.csv" > "$out/lumped-scalar.csv"
"$out/lumped" --contact "$out/lumped-history.csv" > "$out/lumped-psor.csv"
