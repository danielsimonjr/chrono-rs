#!/usr/bin/env bash
# Usage: bash solver-sweep.sh BUILD OUT [--project]
# --project compares both ChSystemDescriptor projection entry points.
# Columns: sequential,scene,warm,omega,sharpness,budget,tolerance,iterations,
#          error,velocity[12],lambda[rows],violation[budget],delta_lambda[budget]
set -euo pipefail
build=$(realpath "${1:?Chrono_core build directory}")
mkdir -p "${2:?output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT

cat > "$tmp/sweep.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <type_traits>
#include "chrono/solver/ChConstraintContactNormal.h"
#include "chrono/solver/ChConstraintRollingNormal.h"
#include "chrono/solver/ChConstraintTwoGenericBoxed.h"
#include "chrono/solver/ChSolverPJacobi.h"
#include "chrono/solver/ChSolverPSOR.h"
#include "chrono/solver/ChSystemDescriptor.h"
#include "chrono/solver/ChVariablesGeneric.h"

using namespace chrono;

template<class Solver>
void run(int scene, bool warm, int budget, double tolerance, bool projection = false) {
    ChVariablesGeneric a(6), b(6);
    ChConstraintTwoGeneric lock(&a, &b), stop(&a, &b);
    ChConstraintTwoGenericBoxed box(&a, &b);
    ChConstraintContactNormal normal;
    ChConstraintContactTangential u, v;
    ChConstraintRollingNormal spin;
    ChConstraintRollingTangential ru, rv;
    ChSystemDescriptor sys;
    sys.BeginInsertion();
    a.GetMass().setIdentity();
    a.GetInvMass().setIdentity();
    b.GetMass().setIdentity();
    b.GetMass() *= 2.;
    b.GetInvMass().setIdentity();
    b.GetInvMass() *= .5;
    a.Force() << -2., 1., -.5, -3., 2., -1.;
    b.Force() << 1., -2., .5, 2., -2., 1.;
    sys.InsertVariables(&a);
    sys.InsertVariables(&b);

    // Even scenes begin with no scalar rows. Odd scenes add three rows.
    if (scene % 2) {
        auto scalar = [&](ChConstraintTwoGeneric& c, bool unilateral, int k,
                          double bias, double cfm, double seed) {
            c.SetMode(unilateral ? ChConstraint::Mode::UNILATERAL : ChConstraint::Mode::LOCK);
            c.Get_Cq_a().setZero();
            c.Get_Cq_b().setZero();
            c.Get_Cq_a()(k) = 1.;
            c.Get_Cq_b()(k+1) = 1.;
            c.SetRightHandSide(bias);
            c.SetComplianceTerm(cfm);
            c.SetLagrangeMultiplier(seed);
            sys.InsertConstraint(&c);
        };
        scalar(lock, false, 0, .25, .125, -.25);
        scalar(stop, true, 1, -1.5, .25, .375);
        box.SetBoxedMinMax(-.5, .25);
        scalar(box, false, 2, .375, .0625, -.125);
    }
    if (scene >= 2) {
        normal.SetTangentialConstraintU(&u);
        normal.SetTangentialConstraintV(&v);
        normal.SetFrictionCoefficient(.5);
        normal.SetCohesion(.125);
        auto row = [&](ChConstraintTwoTuples& r, int k, double seed) {
            auto left = std::make_unique<ChConstraintTuple_1vars<6>>(&a);
            auto right = std::make_unique<ChConstraintTuple_1vars<6>>(&b);
            left->Cq1()(k) = 1.;
            right->Cq1()(k) = -1.;
            r.SetTuples(left.release(), right.release());
            r.SetLagrangeMultiplier(seed);
            r.SetComplianceTerm(.0625 * (k+1));
            r.SetValid(true);
            sys.InsertConstraint(&r);
        };
        row(normal, 0, .5);
        row(u, 1, -.125);
        row(v, 2, .0625);
        if (scene >= 4) {
            spin.SetNormalConstraint(&normal);
            spin.SetRollingConstraintU(&ru);
            spin.SetRollingConstraintV(&rv);
            spin.SetRollingFrictionCoefficient(.25f);
            spin.SetSpinningFrictionCoefficient(.125f);
            row(spin, 3, .125);
            row(ru, 4, -.25);
            row(rv, 5, .125);
        }
    }
    sys.EndInsertion();
    if (projection) {
        // The same locks, stops, interval and contact rows in both sign conventions.
        const int n = sys.CountActiveVariables(), k = sys.CountActiveConstraints();
        for (bool packed : {false, true}) {
            for (int sample = 0; sample < 12; ++sample) {
                int prefix = packed ? n : 0;
                ChVectorDynamic<> x(prefix + k);
                for (int j = 0; j < prefix; ++j) x(j) = .25 * (j - 4);
                for (int j = 0; j < k; ++j) {
                    double value = ((sample * (j + 3) * 7 + 3 * j) % 29 - 12) * .125;
                    if (j == 3 && sample == 2) value = -.125;
                    if (j == 3 && sample == 3) value = 12;
                    x(prefix + j) = packed ? -value : value;
                }
                std::cout << scene << ',' << packed << ',' << sample << ',' << k;
                for (int j = 0; j < x.size(); ++j) std::cout << ',' << x(j);
                if (packed) sys.UnknownsProject(x);
                else sys.ConstraintsProject(x);
                for (int j = 0; j < x.size(); ++j) std::cout << ',' << x(j);
                for (auto c : sys.GetConstraints()) std::cout << ',' << c->GetLagrangeMultiplier();
                std::cout << '\n';
            }
        }
        return;
    }
    Solver s;
    constexpr bool sequential = std::is_same_v<Solver, ChSolverPSOR>;
    if (s.GetTypeAsString() != (sequential ? "PSOR" : "PJACOBI") ||
        s.GetOmega() != (sequential ? 1. : .2) || s.GetSharpnessLambda() != 1.)
        throw std::runtime_error("Unexpected projected sweep settings");
    s.SetMaxIterations(budget);
    s.SetTolerance(tolerance);
    s.EnableWarmStart(warm);
    if (warm) {
        s.SetOmega(.875);
        s.SetSharpnessLambda(.625);
    }
    s.SetRecordViolation(true);
    double error = s.Solve(sys);
    int n = s.GetIterations();
    if (error != s.GetError() || n < 1 || n > budget || s.GetViolationHistory().at(n-1) != error)
        throw std::runtime_error("Unexpected projected sweep diagnostics");
    std::cout << sequential << ',' << scene << ',' << warm << ',' << s.GetOmega() << ','
              << s.GetSharpnessLambda() << ',' << budget << ',' << tolerance << ',' << n << ',' << error;
    for (auto var : {&a, &b})
        for (int k = 0; k < 6; ++k)
            std::cout << ',' << var->State()(k);
    for (auto c : sys.GetConstraints())
        std::cout << ',' << c->GetLagrangeMultiplier();
    for (double x : s.GetViolationHistory())
        std::cout << ',' << x;
    for (double x : s.GetDeltalambdaHistory())
        std::cout << ',' << x;
    std::cout << '\n';
}

int main(int argc, char**) {
    std::cout << std::setprecision(17);
    if (argc > 1) {
        for (int scene : {1,3,5}) run<ChSolverPSOR>(scene, false, 0, 0., true);
        return 0;
    }
    for (int scene = 0; scene < 6; ++scene)
        for (bool warm : {false, true})
            for (auto [limit,tol] : {std::pair{1,0.}, {7,0.}, {12,10.}, {20,.1}, {50,0.}, {500,0.}}) {
                run<ChSolverPJacobi>(scene, warm, limit, tol);
                run<ChSolverPSOR>(scene, warm, limit, tol);
            }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/sweep.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/sweep"
case ${3:-} in
    --project) "$tmp/sweep" --project > "$out/projection.csv" ;;
    "") "$tmp/sweep" > "$out/cpp.csv" ;;
    *) echo "unknown mode: $3" >&2; exit 1 ;;
esac
