#!/usr/bin/env bash
# Usage: bash pjacobi-resistance.sh BUILD OUT [--psor]
# Generate cpp.csv using the original Chrono_core projected Jacobi or PSOR solver.
# Columns: budget,omega,sharpness,warm,tolerance,mu,roll,spin,
# iterations,error,maxDelta,v0..v11,lambdaN,lambdaU,lambdaV,spin,rollU,rollV.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
if (( $# > 3 )) || [[ -n ${3:-} && $3 != --psor ]]; then
    echo "Usage: $0 BUILD OUT [--psor]" >&2
    exit 2
fi
psor=0
if [[ ${3:-} == --psor ]]; then psor=1; fi
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/pjacobi-resistance.cpp" <<'CPP'
#include <array>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <type_traits>
#include "chrono/solver/ChConstraintContactNormal.h"
#include "chrono/solver/ChConstraintRollingNormal.h"
#include "chrono/solver/ChSolverPJacobi.h"
#include "chrono/solver/ChSolverPSOR.h"
#include "chrono/solver/ChSystemDescriptor.h"
#include "chrono/solver/ChVariablesGeneric.h"

using namespace chrono;
using Solver = std::conditional_t<USE_PSOR, ChSolverPSOR, ChSolverPJacobi>;

struct Case {
    double friction;
    float roll, spin;
};

void run(Case test, int budget, double omega, double sharpness, bool warm, double tolerance) {
    ChVariablesGeneric a(6), b(6);
    ChConstraintContactNormal normal;
    ChConstraintContactTangential u, v;
    ChConstraintRollingNormal spin;
    ChConstraintRollingTangential ru, rv;
    ChSystemDescriptor sys;
    sys.BeginInsertion();
    auto variable = [&](ChVariablesGeneric& var, std::array<double, 6> mass,
                        std::array<double, 6> free) {
        var.GetMass().setZero();
        var.GetInvMass().setZero();
        for (int k = 0; k < 6; ++k) {
            var.GetMass()(k,k) = mass[k];
            var.GetInvMass()(k,k) = 1. / mass[k];
            var.Force()(k) = mass[k] * free[k];
        }
        sys.InsertVariables(&var);
    };
    variable(a, {1., 2., 4., 4., 1., 2.}, {-2., 1., -0.5, -3., 2., -1.});
    variable(b, {2., 4., 1., 8., 4., 8.}, {0.5, -1., 0.25, 1., -1., 0.5});

    normal.SetTangentialConstraintU(&u);
    normal.SetTangentialConstraintV(&v);
    normal.SetFrictionCoefficient(test.friction);
    spin.SetNormalConstraint(&normal);
    spin.SetRollingConstraintU(&ru);
    spin.SetRollingConstraintV(&rv);
    spin.SetRollingFrictionCoefficient(test.roll);
    spin.SetSpinningFrictionCoefficient(test.spin);
    auto row = [&](ChConstraintTwoTuples& r, int k, double cfm, double seed) {
        auto left = std::make_unique<ChConstraintTuple_1vars<6>>(&a);
        auto right = std::make_unique<ChConstraintTuple_1vars<6>>(&b);
        left->Cq1()(k) = 1.;
        right->Cq1()(k) = -1.;
        r.SetTuples(left.release(), right.release());  // constraint owns both tuples
        r.SetRightHandSide(0.);
        r.SetComplianceTerm(cfm);
        r.SetLagrangeMultiplier(seed);
        r.SetValid(true);
        sys.InsertConstraint(&r);
    };
    row(normal, 0, 0.125, 0.5);
    row(u, 1, 0.25, -0.125);
    row(v, 2, 0.0625, 0.0625);
    row(spin, 3, 0.125, 0.125);
    row(ru, 4, 0.25, -0.25);
    row(rv, 5, 0.375, 0.125);
    sys.EndInsertion();

    sys.SchurComplementUpdateConstraints(false);
    if (normal.GetSchurComplement() != 1.625 || u.GetSchurComplement() != 1. ||
        v.GetSchurComplement() != 1.3125 || spin.GetSchurComplement() != 0.5 ||
        ru.GetSchurComplement() != 1.5 || rv.GetSchurComplement() != 1.)
        throw std::runtime_error("Unexpected unaveraged diagonal");

    Solver solver;
    solver.SetMaxIterations(budget);
    solver.SetTolerance(tolerance);
    solver.SetOmega(omega);
    solver.SetSharpnessLambda(sharpness);
    solver.EnableWarmStart(warm);
    solver.SetRecordViolation(true);
    const double error = solver.Solve(sys);
    const int n = solver.GetIterations();
    // Each triplet is averaged separately, including CFM.
    if (normal.GetSchurComplement() != 1.3125 || u.GetSchurComplement() != 1.3125 ||
        v.GetSchurComplement() != 1.3125 || spin.GetSchurComplement() != 1. ||
        ru.GetSchurComplement() != 1. || rv.GetSchurComplement() != 1.)
        throw std::runtime_error("Unexpected grouped diagonal");
    if (n < 1 || n > budget || error != solver.GetError() || error != solver.GetViolationHistory().at(n-1))
        throw std::runtime_error("Unexpected iteration diagnostics");
    // The angular projector changes the stored normal impulse, after
    // the translation increment has already been recorded or applied.
    if (!warm && n == 1) {
        double applied = a.State()(0) + 2.;
        if (applied == normal.GetLagrangeMultiplier() || error != 4.)
            throw std::runtime_error("Unexpected first-pass normal or spin residual");
    }
    std::cout << budget << ',' << omega << ',' << sharpness << ',' << warm << ',' << tolerance
              << ',' << test.friction << ',' << test.roll << ',' << test.spin << ',' << n
              << ',' << error << ',' << solver.GetDeltalambdaHistory().at(n-1);
    for (auto var : {&a, &b})
        for (int k = 0; k < 6; ++k)
            std::cout << ',' << var->State()(k);
    for (auto constraint : sys.GetConstraints())
        std::cout << ',' << constraint->GetLagrangeMultiplier();
    std::cout << '\n';
}

int main() {
    std::cout << std::setprecision(17);
    for (Case test : {Case{0.5, 0.f, 0.125f}, Case{0.5, 0.25f, 0.f}, Case{0.5, 0.25f, 0.125f}}) {
        for (int n : {1, 2, 5, 20}) {
            run(test, n, 0.2, 1., false, 0.);
            run(test, n, 0.875, 0.625, true, 0.);
        }
        run(test, 20, 0.875, 0.625, false, 0.01);
        run(test, 20, 1., 1., false, 4.);
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -DUSE_PSOR="$psor" \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/pjacobi-resistance.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/pjacobi-resistance"
"$out/pjacobi-resistance" > "$out/cpp.csv"
