// =============================================================================
// PROJECT CHRONO - http://projectchrono.org
//
// Use of this source code is governed by a BSD-style license that can be found
// in the LICENSE file at the top level of the distribution.
// =============================================================================

#include <array>
#include <limits>
#include <stdexcept>

#include "gtest/gtest.h"

#include "chrono/solver/ChConstraintTwoGeneric.h"
#include "chrono/solver/ChSolverPSOR.h"
#include "chrono/solver/ChVariablesGeneric.h"

using namespace chrono;

namespace {

void set_variable(ChVariablesGeneric& v, double mass, double force) {
    v.GetMass()(0, 0) = mass;
    v.GetInvMass()(0, 0) = 1 / mass;
    v.Force()(0) = force;
    v.State()(0) = 17;
}

TEST(ChSolverPSOR, MassOnly) {
    ChVariablesGeneric a(1);
    set_variable(a, 1, 1);
    ChSystemDescriptor sys;
    sys.BeginInsertion();
    sys.InsertVariables(&a);
    sys.EndInsertion();
    ChSolverPSOR solver;
    for (double factor : {1., 1.25, 0.5, 1.}) {
        sys.SetMassFactor(factor);
        solver.Solve(sys);
        EXPECT_NEAR(a.State()(0), 1 / factor, 1e-14);
        EXPECT_DOUBLE_EQ(a.Force()(0), 1.);
    }
}

TEST(ChSolverPSOR, BilateralWithComplianceAndWarmStart) {
    // One sweep is exact for one scalar constraint. M = diag(2, 3), F = (4, -3),
    // J = (1, -1), bias = 0.25. Solve a M q = F + J^T lambda and J q + bias + cfm lambda = 0.
    ChVariablesGeneric a(1), b(1);
    set_variable(a, 2, 4);
    set_variable(b, 3, -3);
    ChConstraintTwoGeneric row(&a, &b);
    row.Get_Cq_a()(0) = 1;
    row.Get_Cq_b()(0) = -1;
    row.SetRightHandSide(0.25);
    ChSystemDescriptor sys;
    sys.BeginInsertion();
    sys.InsertVariables(&a);
    sys.InsertVariables(&b);
    sys.InsertConstraint(&row);
    sys.EndInsertion();
    ChSolverPSOR solver;
    solver.SetMaxIterations(1);
    for (double factor : {1., 1.25, 0.5, 1.}) {
        sys.SetMassFactor(factor);
        for (double cfm : {0., 0.15}) {
            row.SetComplianceTerm(cfm);
            double expected = -(3 / factor + 0.25) / ((0.5 + 1. / 3) / factor + cfm);
            for (bool warm : {false, true}) {
                SCOPED_TRACE(::testing::Message() << factor << ", " << cfm << ", " << warm);
                solver.EnableWarmStart(warm);
                row.SetLagrangeMultiplier(2.);
                solver.Solve(sys);
                EXPECT_NEAR(row.GetLagrangeMultiplier(), expected, 1e-13);
                EXPECT_NEAR(a.State()(0), (4 + expected) / (2 * factor), 1e-13);
                EXPECT_NEAR(b.State()(0), (-3 - expected) / (3 * factor), 1e-13);
            }
        }
    }
}

TEST(ChSolverPSOR, FrictionDiagonalWithDistinctCompliance) {
    // Three unconstrained scalar projections isolate the shared friction diagonal,
    // including different normal and tangent compliance values.
    ChVariablesGeneric a(3), b(3);
    a.GetMass().setIdentity();
    b.GetMass().setIdentity();
    a.GetInvMass().setIdentity();
    b.GetInvMass().setIdentity();
    a.Force() << -2, 1, -3;
    b.Force().setZero();
    std::array<ChConstraintTwoGeneric, 3> rows;
    ChSystemDescriptor sys;
    sys.BeginInsertion();
    sys.InsertVariables(&a);
    sys.InsertVariables(&b);
    for (int i = 0; i < 3; ++i) {
        auto& row = rows[i];
        row.SetVariables(&a, &b);
        row.SetMode(ChConstraint::Mode::FRICTION);
        row.SetComplianceTerm(0.1 * i);
        row.Get_Cq_a().setZero();
        row.Get_Cq_b().setZero();
        row.Get_Cq_a()(i) = 1;
        row.Get_Cq_b()(i) = -1;
        sys.InsertConstraint(&row);
    }
    sys.EndInsertion();
    ChSolverPSOR solver;
    solver.SetMaxIterations(1);
    for (double factor : {1., 1.25, 0.5, 1.}) {
        sys.SetMassFactor(factor);
        solver.Solve(sys);
        for (int i = 0; i < 3; ++i) {
            double expected = -(a.Force()(i) / factor) / (2 / factor + 0.1);
            EXPECT_NEAR(rows[i].GetLagrangeMultiplier(), expected, 1e-13);
            EXPECT_NEAR(a.State()(i), (a.Force()(i) + expected) / factor, 1e-13);
            EXPECT_NEAR(b.State()(i), -expected / factor, 1e-13);
        }
    }
}

TEST(ChSolverPSOR, UnilateralProjection) {
    ChVariablesGeneric a(1), b(1);
    set_variable(a, 1, -2);
    set_variable(b, 1, 0);
    ChConstraintTwoGeneric row(&a, &b);
    row.Get_Cq_a()(0) = 1;
    row.Get_Cq_b()(0) = -1;
    row.SetMode(ChConstraint::Mode::UNILATERAL);
    ChSystemDescriptor sys;
    sys.BeginInsertion();
    sys.InsertVariables(&a);
    sys.InsertVariables(&b);
    sys.InsertConstraint(&row);
    sys.EndInsertion();
    ChSolverPSOR solver;
    solver.SetMaxIterations(1);
    solver.EnableWarmStart(true);
    for (double factor : {1., 1.25, 0.5, 1.}) {
        sys.SetMassFactor(factor);
        for (double force : {-2., 2.}) {
            row.SetLagrangeMultiplier(3.);
            a.Force()(0) = force;
            solver.Solve(sys);
            double expected = force < 0 ? 1. : 0.;
            EXPECT_NEAR(row.GetLagrangeMultiplier(), expected, 1e-13);
            EXPECT_NEAR(a.State()(0), (force + expected) / factor, 1e-13);
            EXPECT_NEAR(b.State()(0), -expected / factor, 1e-13);
        }
    }
}

TEST(ChSolverPSOR, RejectExternalInverseBeforeChangingState) {
    for (bool constrained : {false, true}) {
        ChVariablesGeneric a(1), b(1);
        set_variable(a, 1, 1);
        set_variable(b, 1, 0);
        ChConstraintTwoGeneric row(&a, &b);
        row.Get_Cq_a()(0) = 1;
        row.Get_Cq_b()(0) = -1;
        ChSystemDescriptor sys;
        sys.BeginInsertion();
        sys.InsertVariables(&a);
        sys.InsertVariables(&b);
        if (constrained)
            sys.InsertConstraint(&row);
        sys.EndInsertion();

        // Reuse the descriptor after a valid local solve, including a cached diagonal.
        ChSolverPSOR solver;
        solver.SetMaxIterations(1);
        solver.Solve(sys);
        const double error = solver.GetError();
        const double diagonal = constrained ? row.GetSchurComplement() : 0.;
        a.State()(0) = 17;
        b.State()(0) = -3;
        row.SetLagrangeMultiplier(.75);
        ChMatrixDynamic<> inverse(2, 2);
        inverse << .6, .1, .1, .4;
        sys.SetMassInverse(inverse);
        for (double factor : {1., 1.25}) {
            sys.SetMassFactor(factor);
            for (bool warm : {false, true}) {
                SCOPED_TRACE(::testing::Message() << constrained << ", " << factor << ", " << warm);
                solver.EnableWarmStart(warm);
                EXPECT_THROW(solver.Solve(sys), std::runtime_error);
                EXPECT_EQ(solver.GetIterations(), 1);
                EXPECT_DOUBLE_EQ(solver.GetError(), error);
                EXPECT_DOUBLE_EQ(a.State()(0), 17.);
                EXPECT_DOUBLE_EQ(b.State()(0), -3.);
                EXPECT_DOUBLE_EQ(row.GetLagrangeMultiplier(), .75);
                if (constrained)
                    EXPECT_DOUBLE_EQ(row.GetSchurComplement(), diagonal);
            }
        }
    }
}

TEST(ChSolverPSOR, InvalidFactor) {
    ChVariablesGeneric a(1);
    set_variable(a, 1, 1);
    ChSystemDescriptor sys;
    sys.BeginInsertion();
    sys.InsertVariables(&a);
    sys.EndInsertion();
    ChSolverPSOR solver;
    for (double factor : {0., -1., std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity()}) {
        sys.SetMassFactor(factor);
        EXPECT_THROW(solver.Solve(sys), std::invalid_argument);
        EXPECT_DOUBLE_EQ(a.State()(0), 17.);
    }
}

}  // namespace
