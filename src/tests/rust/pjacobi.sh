#!/usr/bin/env bash
# Usage: bash pjacobi.sh BUILD OUT [--psor]
# Requires an existing shared Chrono_core build, C++17 and Python 3.
# cpp.csv: budget,omega,sharpness,warm,tolerance,iterations,error,maxDelta,
#          velocityA,velocityB,velocityC,lambdaAB,lambdaAC,lambdaBC (no header)
# boxed.csv: budget,omega,sharpness,warm,tolerance,biasAB,biasAC,seedAC,
#            iterations,error,maxDelta,velocityA,velocityB,velocityC,lambdaAB,lambdaAC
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
cat > "$out/pjacobi.cpp" <<'CPP'
#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <type_traits>
#include "chrono/solver/ChConstraintTwoGenericBoxed.h"
#include "chrono/solver/ChSolverPJacobi.h"
#include "chrono/solver/ChSolverPSOR.h"
#include "chrono/solver/ChSystemDescriptor.h"
#include "chrono/solver/ChVariablesGeneric.h"

using namespace chrono;
using Solver = std::conditional_t<USE_PSOR, ChSolverPSOR, ChSolverPJacobi>;

void run(int budget, double omega, double sharp, bool warm, double tolerance,
         bool boxed = false, double biasAB = 0., double biasAC = 0., double seedAC = 0.) {
    ChSystemDescriptor sys;
    ChVariablesGeneric a(1), b(1), c(1);
    sys.BeginInsertion();
    auto variable = [&](ChVariablesGeneric& v, double mass, double free) {
        v.GetMass()(0,0) = mass;
        v.GetInvMass()(0,0) = 1. / mass;
        v.Force()(0) = mass * free;
        sys.InsertVariables(&v);
    };
    variable(a, 1., boxed ? 0. : -2.);
    variable(b, 2., boxed ? 0. : 0.5);
    variable(c, 4., boxed ? 0. : 1.);
    ChConstraintTwoGeneric eq(&a, &b), uni(&a, &c), bc(&b, &c);
    ChConstraintTwoGenericBoxed boundAB(&a, &b), boundAC(&a, &c);
    ChConstraintTwoGeneric& ab = boxed ? boundAB : eq;
    ChConstraintTwoGeneric& ac = boxed ? boundAC : uni;
    auto row = [&](ChConstraintTwoGeneric& r, bool unilateral, double bias, double cfm, double seed) {
        r.SetMode(unilateral ? ChConstraint::Mode::UNILATERAL : ChConstraint::Mode::LOCK);
        r.Get_Cq_a()(0) = 1.;
        r.Get_Cq_b()(0) = -1.;
        r.SetRightHandSide(bias);
        r.SetComplianceTerm(cfm);
        r.SetLagrangeMultiplier(seed);
        sys.InsertConstraint(&r);
    };
    if (boxed) {
        boundAB.SetBoxedMinMax(-2., 2.);
        boundAC.SetBoxedMinMax(-0.25, 0.25);
        row(ab, false, biasAB, 0.125, 0.);
        row(ac, false, biasAC, 0.25, seedAC);
    } else {
        row(ab, false, 0.25, 0.125, -0.25);
        row(ac, true, 2.5, 0.25, 0.125);
        row(bc, true, -0.75, 0.125, 0.5);
    }
    sys.EndInsertion();

    Solver solver;
    if (!USE_PSOR && (solver.GetOmega() != 0.2 || solver.GetSharpnessLambda() != 1.))
        throw std::runtime_error("Unexpected PJacobi defaults");
    solver.SetMaxIterations(budget);
    solver.EnableWarmStart(warm);
    solver.SetTolerance(tolerance);
    solver.SetOmega(omega);
    solver.SetSharpnessLambda(sharp);
    solver.SetRecordViolation(true);
    const double error = solver.Solve(sys);
    const int n = solver.GetIterations();
    if (n <= 0 || n > budget || solver.GetError() != error ||
        solver.GetViolationHistory().at(n-1) != error)
        throw std::runtime_error("Inconsistent solver history");
    std::cout << budget << ',' << omega << ',' << sharp << ',' << warm << ',' << tolerance;
    if (boxed)
        std::cout << ',' << biasAB << ',' << biasAC << ',' << seedAC;
    std::cout << ',' << n << ',' << error << ',' << solver.GetDeltalambdaHistory().at(n-1)
              << ',' << a.State()(0) << ',' << b.State()(0) << ',' << c.State()(0)
              << ',' << ab.GetLagrangeMultiplier() << ',' << ac.GetLagrangeMultiplier();
    if (!boxed)
        std::cout << ',' << bc.GetLagrangeMultiplier();
    std::cout << '\n';
}

int main(int argc, char**) {
    // No constraint rows. The free velocity is still scattered, and the
    // strict stopping test determines how many empty sweeps are reported.
    for (double tolerance : {0., 1e-12}) {
        ChSystemDescriptor sys;
        ChVariablesGeneric v(1);
        sys.BeginInsertion();
        v.GetMass()(0,0) = 2.;
        v.GetInvMass()(0,0) = .5;
        v.Force()(0) = 6.;
        sys.InsertVariables(&v);
        sys.EndInsertion();
        Solver solver;
        solver.SetMaxIterations(7);
        solver.SetTolerance(tolerance);
        solver.SetRecordViolation(true);
        const int expected = tolerance > 0. ? 1 : 7;
        if (solver.Solve(sys) != 0. || solver.GetIterations() != expected ||
            solver.GetDeltalambdaHistory().at(expected - 1) != 0. || v.State()(0) != 3.)
            throw std::runtime_error("Unexpected empty solve");
    }
    std::cout << std::setprecision(17);
    if (argc == 2) {
        for (double sign : {-1., 1.}) {
            for (int n : {1, 2, 5, 20}) {
                run(n, 1., 1., false, 0., true, sign * 1.625, sign * 0.375);
                run(n, 0.875, 0.625, false, 0., true, sign * 1.625, sign * 0.375);
            }
            // Isolate the strict boundary comparisons in Violation().
            for (double gap : {0., 0.00005, 0.0001, 0.00015}) {
                double seed = sign * (0.25 - gap);
                run(1, 0.875, 0.625, true, 0., true, 0., sign * 0.75, seed);
                run(5, 0.875, 0.625, true, 1e-8, true, 0., sign * 0.75, seed);
            }
        }
        return 0;
    }
    for (int n : {1, 2, 5, 20}) {
        run(n, 0.2, 1., false, 0.);
        run(n, 1., 1., false, 0.);
        run(n, 0.875, 0.625, false, 0.);
        run(n, 0.875, 0.625, true, 0.);
    }
    run(20, 1., 1., false, 2.25);
    run(20, 1., 1., false, 0.01);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -DUSE_PSOR="$psor" \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/pjacobi.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/pjacobi"
"$out/pjacobi" > "$out/cpp.csv"
"$out/pjacobi" --boxed > "$out/boxed.csv"
# The independent recurrence below assumes simultaneous Jacobi updates.
if (( psor )); then exit 0; fi
python3 - "$out/cpp.csv" "$out/boxed.csv" <<'PY'
import csv
import math
import sys

rows = list(csv.reader(open(sys.argv[1])))
assert len(rows) == 18
peak = 0.
for row in rows:
    budget, omega, sharp, warm, tol, *actual = map(float, row)
    # Chrono retains seeded multipliers but initializes the primal state
    # from mass-inverted forces only. It applies only the multiplier deltas.
    q = [-2., .5, 1.]
    lam = [-.25, .125, .5] if warm else [0.] * 3
    for n in range(1, int(budget)+1):
        residual = [q[0]-q[1]+.25+.125*lam[0], q[0]-q[2]+2.5+.25*lam[1],
                    q[1]-q[2]-.75+.125*lam[2]]
        violation = max(abs(residual[0]), -residual[1], -residual[2])
        trial = [l - omega*r/d for l,r,d in zip(lam, residual, [1.625,1.5,.875])]
        projected = [trial[0], max(0., trial[1]), max(0., trial[2])]
        delta = [sharp*(p-l) for l,p in zip(lam, projected)]
        lam = [l+d for l,d in zip(lam,delta)]
        x,y,z = delta
        q = [q[0]+(x+y), q[1]+.5*(-x+z), q[2]-.25*(y+z)]
        if violation < tol:
            break
    expected = [n, violation, max(map(abs,delta)), *q, *lam]
    assert len(actual) == len(expected) and all(math.isfinite(v) for v in actual)
    err = max(abs(u-v) for u,v in zip(actual,expected))
    assert err < 1e-13, (row, expected, err)
    peak = max(peak, err)
print(f"Validated {len(rows)} PJacobi solves, max absolute error {peak:.3g}")

rows = list(csv.reader(open(sys.argv[2])))
assert len(rows) == 32
peak = 0.
for row in rows:
    budget, omega, sharp, warm, tol, bias0, bias1, seed, *actual = map(float, row)
    q = [0.] * 3
    lam = [0., seed]
    for n in range(1, int(budget)+1):
        residual = [q[0]-q[1]+bias0+.125*lam[0], q[0]-q[2]+bias1+.25*lam[1]]
        violation = 0.
        delta = []
        for l,r,d,m in zip(lam,residual,[1.625,1.5],[2.,.25]):
            if not (l-1e-4 < -m or l+1e-4 > m):
                violation = max(violation, abs(r))
            projected = min(m,max(-m,l-omega*r/d))
            delta.append(sharp*(projected-l))
        lam = [l+d for l,d in zip(lam,delta)]
        x,y = delta
        q = [q[0]+(x+y), q[1]-.5*x, q[2]-.25*y]
        if violation < tol:
            break
    expected = [n,violation,max(map(abs,delta)),*q,*lam]
    assert len(actual) == len(expected) and all(math.isfinite(v) for v in actual)
    err = max(abs(u-v) for u,v in zip(actual,expected))
    assert err < 1e-13, (row, expected, err)
    peak = max(peak,err)
print(f"Validated {len(rows)} boxed solves, max absolute error {peak:.3g}")
PY
