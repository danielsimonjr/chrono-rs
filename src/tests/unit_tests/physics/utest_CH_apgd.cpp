// =============================================================================
// PROJECT CHRONO - http://projectchrono.org
//
// Copyright (c) 2026 projectchrono.org
// All rights reserved.
//
// Use of this source code is governed by a BSD-style license that can be found
// in the LICENSE file at the top level of the distribution and at
// http://projectchrono.org/license-chrono.txt.
//
// =============================================================================

#include <limits>

#include "gtest/gtest.h"
#include "chrono/solver/ChConstraintTwoGeneric.h"
#include "chrono/solver/ChSolverAPGD.h"
#include "chrono/solver/ChSystemDescriptor.h"
#include "chrono/solver/ChVariablesGeneric.h"

using namespace chrono;

namespace {

struct Problem {
    ChSystemDescriptor sys;
    ChVariablesGeneric a{1};
    ChVariablesGeneric b{1};
    ChConstraintTwoGeneric first{&a, &b};
    ChConstraintTwoGeneric second{&a, &b};
    ChSolverAPGD solver;

    Problem() {
        sys.BeginInsertion();
        for (auto v : {&a, &b}) {
            v->GetMass()(0, 0) = 1;
            v->GetInvMass()(0, 0) = 1;
            v->Force()(0) = 0;
            sys.InsertVariables(v);
        }
        solver.SetMaxIterations(150);
        solver.SetTolerance(1e-11);
        solver.EnableWarmStart(true);
    }

    void Add(ChConstraintTwoGeneric& row, double ja, double jb, double rhs, double seed, bool unilateral = false) {
        row.SetMode(unilateral ? ChConstraint::Mode::UNILATERAL : ChConstraint::Mode::LOCK);
        row.Get_Cq_a()(0) = ja;
        row.Get_Cq_b()(0) = jb;
        row.SetRightHandSide(-rhs);
        row.SetLagrangeMultiplier(seed);
        sys.InsertConstraint(&row);
    }

    double Solve() {
        sys.EndInsertion();
        return solver.Solve(sys);
    }
};

TEST(Apgd, UnitSeed) {
    for (double rhs : {1., 2.}) {
        Problem p;
        p.Add(p.first, 1, 0, rhs, 1);
        EXPECT_EQ(p.Solve(), 0.);
        EXPECT_EQ(p.first.GetLagrangeMultiplier(), rhs);
        EXPECT_EQ(p.a.State()(0), rhs);
        EXPECT_EQ(p.solver.GetIterations(), 0);
    }
}

TEST(Apgd, NullDirectionAndProjection) {
    Problem p;
    p.Add(p.first, 1, 0, 1, 0, true);
    p.Add(p.second, -1, 0, -1, 0, true);
    EXPECT_NEAR(p.Solve(), 0., 1e-11);
    EXPECT_NEAR(p.first.GetLagrangeMultiplier(), 1., 1e-11);
    EXPECT_EQ(p.second.GetLagrangeMultiplier(), 0.);
}

TEST(Apgd, RetryUsesTheSameGradient) {
    // N = diag(1,16). The seed displacement (-1,0) gives L=1.
    // The first descent direction is (0,-16) and needs four doublings.
    Problem p;
    p.Add(p.first, 1, 0, 0, 0);
    p.Add(p.second, 0, 4, 32, 1);
    p.solver.SetMaxIterations(1);
    EXPECT_NEAR(p.Solve(), 0., 1e-11);
    EXPECT_EQ(p.first.GetLagrangeMultiplier(), 0.);
    EXPECT_EQ(p.second.GetLagrangeMultiplier(), 2.);
    EXPECT_EQ(p.b.State()(0), 8.);
}

TEST(Apgd, ProjectedFixedPoint) {
    Problem p;
    p.Add(p.first, 1, 0, -2, 0, true);
    EXPECT_EQ(p.Solve(), 0.);
    EXPECT_EQ(p.first.GetLagrangeMultiplier(), 0.);
    EXPECT_EQ(p.solver.GetIterations(), 0);
}

TEST(Apgd, ZeroIterationBudgetPreservesTheSeed) {
    Problem p;
    p.Add(p.first, 1, 0, 1, 0.25);
    p.solver.SetMaxIterations(0);
    EXPECT_DOUBLE_EQ(p.Solve(), 0.75);
    EXPECT_EQ(p.first.GetLagrangeMultiplier(), 0.25);
    EXPECT_EQ(p.a.State()(0), 0.25);
}

TEST(Apgd, SingularRowIsBounded) {
    Problem p;
    p.Add(p.first, 0, 0, 1, 0);
    p.solver.SetMaxIterations(3);
    EXPECT_EQ(p.Solve(), 1.);
    EXPECT_EQ(p.solver.GetIterations(), 3);
    EXPECT_TRUE(std::isfinite(p.first.GetLagrangeMultiplier()));
}

TEST(Apgd, LargeSeedDoesNotHideBilateralError) {
    Problem p;
    p.Add(p.first, 1, 0, 1e16 - 2, 1e16);
    p.Add(p.second, 0, 1, 1e16 - 2, 1e16);
    EXPECT_EQ(p.Solve(), 0.);
    EXPECT_EQ(p.first.GetLagrangeMultiplier(), 1e16 - 2);
    EXPECT_EQ(p.second.GetLagrangeMultiplier(), 1e16 - 2);
}

TEST(Apgd, InverseMassSuppliesInitialScale) {
    Problem p;
    p.Add(p.first, 1, 0, 2e-12, 1);
    p.sys.EndInsertion();
    p.solver.SetTolerance(1e-24);
    ChMatrixDynamic<> inverse = 1e-12 * ChMatrixDynamic<>::Identity(2, 2);
    p.sys.SetMassInverse(inverse);
    EXPECT_NEAR(p.solver.Solve(p.sys), 0., 1e-24);
    EXPECT_NEAR(p.first.GetLagrangeMultiplier(), 2., 1e-12);
}

TEST(Apgd, FiniteQuadraticBoundWithHugeStep) {
    Problem p;
    p.a.GetInvMass()(0, 0) = 1e-200;
    p.Add(p.first, 1, 0, 1, 0);
    EXPECT_NEAR(p.Solve(), 0., 1e-12);
    EXPECT_NEAR(p.first.GetLagrangeMultiplier() / 1e200, 1., 1e-12);
}

TEST(Apgd, SubnormalSchurScale) {
    for (double seed : {0., 1.}) {
        Problem p;
        const double tiny = 1e-320;
        p.solver.SetTolerance(std::numeric_limits<double>::denorm_min());
        p.a.GetInvMass()(0, 0) = tiny;
        p.Add(p.first, 1, 0, seed == 0 ? tiny : 2 * tiny, seed);
        EXPECT_EQ(p.Solve(), 0.);
        EXPECT_EQ(p.first.GetLagrangeMultiplier(), seed + 1.);
    }
}

TEST(Apgd, OverflowingResidualProbePreservesFiniteWarmStart) {
    Problem p;
    // The gradient at the seed is -x. The unprojected probe x - (-x)
    // overflows even though the bilateral residual and M^-1 J' x fit.
    const double x = std::ldexp(1., 1023);
    p.solver.SetMaxIterations(0);
    p.a.GetInvMass()(0, 0) = 0.5;
    p.Add(p.first, 1, 0, 1.5 * x, x);
    EXPECT_EQ(p.Solve(), x);
    EXPECT_EQ(p.first.GetLagrangeMultiplier(), x);
}

TEST(Apgd, OverflowingTrialRecoversByBacktracking) {
    Problem p;
    p.b.GetInvMass()(0, 0) = std::ldexp(1., 30);
    p.Add(p.first, 1, 0, 0, 0);
    p.Add(p.second, 0, 1, std::ldexp(1., 500), 1);
    EXPECT_EQ(p.Solve(), 0.);
    EXPECT_EQ(p.second.GetLagrangeMultiplier(), std::ldexp(1., 470));
}

}  // namespace
