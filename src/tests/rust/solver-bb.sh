#!/usr/bin/env bash
# Usage: bash solver-bb.sh BUILD OUT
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

cat > "$tmp/solver.cpp" <<'CPP'
#include "chrono/solver/ChSolverBB.h"
#include "chrono/solver/ChConstraintContactNormal.h"
#include "chrono/solver/ChConstraintTwoGeneric.h"
#include "chrono/solver/ChSystemDescriptor.h"
#include "chrono/solver/ChVariablesGeneric.h"
#include "chrono/solver/ChConstraintTwoGenericBoxed.h"
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
using namespace chrono;

void run(int scene, bool warm, bool precondition, int limit, double tol, int window, int backtrace) {
    ChVariablesGeneric a(3), b(3);
    ChConstraintTwoGeneric joint(&a, &b), stop(&a, &b);
    ChConstraintTwoGenericBoxed box(&a, &b);
    ChConstraintContactNormal normal;
    ChConstraintContactTangential u, v;
    ChSystemDescriptor sys;
    sys.BeginInsertion();
    bool high = scene >= 4;
    bool contact = scene == 2 || scene == 3;
    a.GetMass().setIdentity();
    a.GetInvMass().setIdentity();
    b.GetMass().setIdentity();
    b.GetMass() *= 2.;
    b.GetInvMass().setIdentity();
    b.GetInvMass() *= .5;
    a.Force() << -2., 1., -.5;
    b.Force() << 1., -2., .5;
    if (high) {
        // A first objective above Chrono's 1e30 Armijo comparison floor.
        a.GetMass()(0,0) = 1. / 1048576.;
        a.GetInvMass()(0,0) = 1048576.;
        a.Force()(0) = 1e18 / 1048576.;
    }
    if (scene == 5) {
        // Two distinct large eigenvalues expose the nonmonotone window.
        a.GetMass()(1,1) = 1. / 134217728.;
        a.GetInvMass()(1,1) = 134217728.;
        a.Force()(1) = 1e18 / 134217728.;
    }
    sys.InsertVariables(&a);
    sys.InsertVariables(&b);
    if (scene != 0 && scene != 2) {
        joint.SetMode(ChConstraint::Mode::LOCK);
        joint.Get_Cq_a() << 1., 0., 0.;
        joint.Get_Cq_b() << 0., 1., 0.;
        joint.SetRightHandSide(.25);
        joint.SetComplianceTerm(.125);
        joint.SetLagrangeMultiplier(-.25);
        sys.InsertConstraint(&joint);
    }
    if (scene == 1 || scene == 3 || high) {
        stop.SetMode(high ? ChConstraint::Mode::LOCK : ChConstraint::Mode::UNILATERAL);
        stop.Get_Cq_a() << .25, 1., 0.;
        stop.Get_Cq_b() << 0., 0., -1.;
        if (scene == 5) stop.Get_Cq_a()(0) = 0.;
        stop.SetRightHandSide(-1.);
        stop.SetLagrangeMultiplier(-.75);
        sys.InsertConstraint(&stop);
        box.SetMode(ChConstraint::Mode::LOCK);
        box.SetBoxedMinMax(-.5, .25);
        box.Get_Cq_a() << 0., 1., -1.;
        box.Get_Cq_b() << -1., 0., 0.;
        box.SetRightHandSide(.375);
        box.SetLagrangeMultiplier(.875);
        if (scene != 5) sys.InsertConstraint(&box);
    }
    if (contact) {
        normal.SetTangentialConstraintU(&u);
        normal.SetTangentialConstraintV(&v);
        normal.SetFrictionCoefficient(.5);
        auto row = [&](ChConstraintTwoTuples& r, int k, double seed) {
            auto left = std::make_unique<ChConstraintTuple_1vars<3>>(&a);
            auto right = std::make_unique<ChConstraintTuple_1vars<3>>(&b);
            left->Cq1()(k) = 1.;
            right->Cq1()(k) = -1.;
            r.SetTuples(left.release(), right.release());
            r.SetLagrangeMultiplier(seed);
            r.SetComplianceTerm(.0625 * k);
            r.SetValid(true);
            sys.InsertConstraint(&r);
        };
        row(normal, 0, .5);
        row(u, 1, -.5);
        row(v, 2, .375);
    }
    sys.EndInsertion();

    ChSolverBB s;
    if (s.GetMaxStepsArmijoLineSearch() != 10 || s.GetMaxStepsArmijoBacktrace() != 3 ||
        s.GetError() != 1e30 || s.GetTypeAsString() != "BARZILAIBORWEIN")
        throw std::runtime_error("Unexpected BB defaults");
    s.SetMaxIterations(limit);
    s.SetTolerance(tol);
    s.EnableWarmStart(warm);
    s.EnableDiagonalPreconditioner(precondition);
    s.SetMaxStepsArmijoLineSearch(window);
    s.SetMaxStepsArmijoBacktrace(backtrace);
    s.SetRecordViolation(true);
    double residual = s.Solve(sys);
    if (residual != s.GetError() || s.GetIterations() < 1 || s.GetIterations() > limit)
        throw std::runtime_error("Unexpected BB result");
    std::cout << scene << ',' << warm << ',' << precondition << ',' << limit << ',' << tol
              << ',' << s.GetMaxStepsArmijoLineSearch() << ',' << s.GetMaxStepsArmijoBacktrace()
              << ',' << s.GetIterations() << ',' << s.GetError() << ',' << s.GetViolationHistory().at(s.GetIterations()-1);
    for (auto var : {&a, &b})
        for (int k = 0; k < 3; ++k)
            std::cout << ',' << var->State()(k);
    for (auto c : sys.GetConstraints())
        std::cout << ',' << c->GetLagrangeMultiplier();
    for (auto x : s.GetViolationHistory())
        std::cout << ',' << x;
    for (auto x : s.GetDeltalambdaHistory())
        std::cout << ',' << x;
    std::cout << '\n';
}

int main() {
    std::cout << std::setprecision(17);
    for (int scene = 0; scene < 4; ++scene) {
        for (bool warm : {false, true}) {
            for (bool precondition : {false, true}) {
                run(scene, warm, precondition, 1, 0., 10, 3);
                run(scene, warm, precondition, 7, 0., 0, 0);
                run(scene, warm, precondition, 30, .02, 2, 1);
            }
        }
    }
    for (int window : {0, 1, 2}) run(5, false, false, 2, 0., window, 1);
    for (int limit : {1, 2, 4})
        for (int window : {0, 2})
            for (int backtrace : {0, 1, 3})
                run(4, false, false, limit, 0., window, backtrace);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" "$tmp/solver.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/solver"
"$tmp/solver" > "$out/cpp.csv"
