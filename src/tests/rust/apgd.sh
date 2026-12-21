#!/usr/bin/env bash
# Usage: bash apgd.sh BUILD OUT
# Requires a shared Chrono_core build and C++17. All CSV files are headerless.
# apgd.csv: budget,warm,tolerance,iterations,error,v0..v2,lambdaAB,lambdaAC,lambdaBC
# apgd-contact.csv: budget,warm,tolerance,mu,cohesion,biasN,iterations,error,
#                   v0..v5,lambdaJoint,lambdaN,lambdaU,lambdaV
# apgd-history.csv: variables,rows,budget,warm,tolerance,iterations,return,error,
#                   violation[budget],delta_lambda[budget],velocity,lambda
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/apgd.cpp" <<'CPP'
#include <array>
#include <cmath>
#include <iomanip>
#include <fstream>
#include <iostream>
#include <memory>
#include <stdexcept>
#include "chrono/solver/ChConstraintContactNormal.h"
#include "chrono/solver/ChConstraintTwoGeneric.h"
#include "chrono/solver/ChSolverAPGD.h"
#include "chrono/solver/ChSystemDescriptor.h"
#include "chrono/solver/ChVariablesGeneric.h"

using namespace chrono;


std::ofstream history;

void solve(ChSystemDescriptor& sys, int budget, bool warm, double tolerance, bool edge = false) {
    ChSolverAPGD solver;
    solver.SetMaxIterations(budget);
    solver.SetTolerance(tolerance);
    solver.EnableWarmStart(warm);
    solver.SetRecordViolation(true);
    const double error = solver.Solve(sys);
    const int n = solver.GetIterations();
    history << sys.CountActiveVariables() << ',' << sys.CountActiveConstraints()
            << ',' << budget << ',' << warm << ',' << tolerance << ',' << n
            << ',' << error << ',' << solver.GetError();
    for (double x : solver.GetViolationHistory())
        history << ',' << x;
    for (double x : solver.GetDeltalambdaHistory())
        history << ',' << x;
    for (auto var : sys.GetVariables())
        for (int k = 0; k < var->State().size(); ++k)
            history << ',' << var->State()(k);
    for (auto constraint : sys.GetConstraints())
        history << ',' << constraint->GetLagrangeMultiplier();
    history << '\n';
    if (edge)
        return;
    // Chrono breaks before incrementing its zero-based index on convergence.
    if (!std::isfinite(error) || error != solver.GetError() || n < 0 || n > budget ||
        (n < budget) != (error < tolerance))
        throw std::runtime_error("Unexpected APGD diagnostics");
    std::cout << ',' << n << ',' << error;
    for (auto var : sys.GetVariables())
        for (int k = 0; k < var->State().size(); ++k)
            std::cout << ',' << var->State()(k);
    for (auto constraint : sys.GetConstraints())
        std::cout << ',' << constraint->GetLagrangeMultiplier();
    std::cout << '\n';
}

// The bilateral and unilateral rows from pjacobi.sh.
void scalar(int budget, bool warm, double tolerance) {
    ChSystemDescriptor sys;
    ChVariablesGeneric a(1), b(1), c(1);
    sys.BeginInsertion();
    auto variable = [&](ChVariablesGeneric& v, double mass, double free) {
        v.GetMass()(0,0) = mass;
        v.GetInvMass()(0,0) = 1. / mass;
        v.Force()(0) = mass * free;
        sys.InsertVariables(&v);
    };
    variable(a, 1., -2.);
    variable(b, 2., 0.5);
    variable(c, 4., 1.);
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
    solve(sys, budget, warm, tolerance);
}

// The joint and sliding cone from pjacobi-contact.sh.
struct Case {
    double friction, cohesion, bias;
};

void contact(Case test, int budget, bool warm, double tolerance) {
    ChVariablesGeneric a(3), b(3);
    ChConstraintTwoGeneric joint(&a, &b);
    ChConstraintContactNormal normal;
    ChConstraintContactTangential u, v;
    ChSystemDescriptor sys;
    sys.BeginInsertion();
    // Diagonal inverse mass [1, .5, .25, .5, .25, 1].
    // Free velocities [-2, 1, -.5, .5, -1, .25].
    auto variable = [&](ChVariablesGeneric& var, std::array<double, 3> mass,
                        std::array<double, 3> free) {
        var.GetMass().setZero();
        var.GetInvMass().setZero();
        for (int k = 0; k < 3; ++k) {
            var.GetMass()(k,k) = mass[k];
            var.GetInvMass()(k,k) = 1. / mass[k];
            var.Force()(k) = mass[k] * free[k];
        }
        sys.InsertVariables(&var);
    };
    variable(a, {1., 2., 4.}, {-2., 1., -0.5});
    variable(b, {2., 4., 1.}, {0.5, -1., 0.25});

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

    std::cout << ',' << test.friction << ',' << test.cohesion << ',' << test.bias;
    solve(sys, budget, warm, tolerance);
}

// Empty early return and an unconverged iterate above the initial 10e30 error.
void edge_cases() {
    for (bool empty : {true, false}) {
        ChVariablesGeneric a(1), b(1);
        ChConstraintTwoGeneric first(&a, &b), second(&a, &b);
        ChSystemDescriptor sys;
        sys.BeginInsertion();
        a.GetMass()(0,0) = a.GetInvMass()(0,0) = 1.;
        b.GetMass()(0,0) = .5;
        b.GetInvMass()(0,0) = 2.;
        a.Force()(0) = empty ? -1. : 1e34;
        b.Force()(0) = empty ? .25 : .5e34;
        sys.InsertVariables(&a);
        sys.InsertVariables(&b);
        if (!empty) {
            first.SetMode(ChConstraint::Mode::LOCK);
            first.Get_Cq_a()(0) = 1.;
            first.Get_Cq_b()(0) = 0.;
            second.SetMode(ChConstraint::Mode::LOCK);
            second.Get_Cq_a()(0) = 0.;
            second.Get_Cq_b()(0) = 1.;
            sys.InsertConstraint(&first);
            sys.InsertConstraint(&second);
        }
        sys.EndInsertion();
        solve(sys, 1, false, 0., true);
    }
}

int main(int argc, char** argv) {
    history.open(argv[1], std::ios::app);
    history << std::setprecision(17);
    std::cout << std::setprecision(17);
    auto sweep = [](auto test) {
        for (bool warm : {false, true}) {
            auto run = [&](int budget, double tolerance) {
                std::cout << budget << ',' << warm << ',' << tolerance;
                test(budget, warm, tolerance);
            };
            for (int budget : {1, 2, 5, 20})
                run(budget, 0.);
            for (double tolerance : {10., .01, 1e-6})
                run(50, tolerance);
        }
    };
    if (argc == 2) {
        sweep(scalar);
    } else {
        for (Case test : {Case{0.5, 0., 0.}, Case{0.5, 0.375, 2.875},
                          Case{0., 0.25, 3.5}, Case{0.75, 0.125, 6.}})
            sweep([&](int n, bool warm, double tol) { contact(test, n, warm, tol); });
        edge_cases();
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/apgd.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/apgd"
: > "$out/apgd-history.csv"
"$out/apgd" "$out/apgd-history.csv" > "$out/apgd.csv"
"$out/apgd" "$out/apgd-history.csv" --contact > "$out/apgd-contact.csv"
