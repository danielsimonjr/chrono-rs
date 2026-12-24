#!/usr/bin/env bash
# Usage: bash pjacobi-contact.sh BUILD OUT [--psor]
# Generate cpp.csv using the original Chrono_core projected Jacobi or PSOR solver.
# Columns: budget,omega,sharpness,warm,tolerance,mu,cohesion,biasN,
# iterations,error,maxDelta,v0..v5,lambdaJoint,lambdaN,lambdaU,lambdaV.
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
cat > "$out/pjacobi-contact.cpp" <<'CPP'
#include <array>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <type_traits>
#include "chrono/solver/ChConstraintContactNormal.h"
#include "chrono/solver/ChConstraintTwoGeneric.h"
#include "chrono/solver/ChSolverPJacobi.h"
#include "chrono/solver/ChSolverPSOR.h"
#include "chrono/solver/ChSystemDescriptor.h"
#include "chrono/solver/ChVariablesGeneric.h"

using namespace chrono;
using Solver = std::conditional_t<USE_PSOR, ChSolverPSOR, ChSolverPJacobi>;

struct Case {
    double friction, cohesion, bias;
};

void run(Case test, int budget, double omega, double sharpness, bool warm, double tolerance) {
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

    sys.SchurComplementUpdateConstraints(false);
    if (joint.GetSchurComplement() != 1.375 || normal.GetSchurComplement() != 1.625 ||
        u.GetSchurComplement() != 1. || v.GetSchurComplement() != 1.3125)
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
    // Both solvers average the three friction diagonals including their CFM.
    if (joint.GetSchurComplement() != 1.375 || normal.GetSchurComplement() != 1.3125 ||
        u.GetSchurComplement() != 1.3125 || v.GetSchurComplement() != 1.3125)
        throw std::runtime_error("Unexpected grouped diagonal");
    if (n < 1 || n > budget || error != solver.GetError() || error != solver.GetViolationHistory().at(n-1))
        throw std::runtime_error("Unexpected iteration diagnostics");
    std::cout << budget << ',' << omega << ',' << sharpness << ',' << warm << ',' << tolerance
              << ',' << test.friction << ',' << test.cohesion << ',' << test.bias << ',' << n
              << ',' << error << ',' << solver.GetDeltalambdaHistory().at(n-1);
    for (auto var : {&a, &b})
        for (int k = 0; k < 3; ++k)
            std::cout << ',' << var->State()(k);
    for (auto constraint : sys.GetConstraints())
        std::cout << ',' << constraint->GetLagrangeMultiplier();
    std::cout << '\n';
}

int main() {
    std::cout << std::setprecision(17);
    for (Case test : {Case{0.5, 0., 0.}, Case{0.5, 0.375, 2.875},
                      Case{0., 0.25, 3.5}, Case{0.75, 0.125, 6.}}) {
        for (int n : {1, 2, 5, 20}) {
            run(test, n, 0.2, 1., false, 0.);
            run(test, n, 0.875, 0.625, true, 0.);
        }
        run(test, 20, 0.875, 0.625, false, 0.01);
        run(test, 20, 1., 1., false, 2.75);
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -DUSE_PSOR="$psor" \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/pjacobi-contact.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/pjacobi-contact"
"$out/pjacobi-contact" > "$out/cpp.csv"
