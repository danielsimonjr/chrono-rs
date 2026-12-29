// =============================================================================
// PROJECT CHRONO - http://projectchrono.org
//
// Use of this source code is governed by a BSD-style license that can be found
// in the LICENSE file at the top level of the distribution.
// =============================================================================

#include <limits>
#include <stdexcept>

#include "gtest/gtest.h"

#include "chrono/solver/ChConstraintTwoGeneric.h"
#include "chrono/solver/ChSolverAPGD.h"
#include "chrono/solver/ChSolverBB.h"
#include "chrono/solver/ChSolverPJacobi.h"
#include "chrono/solver/ChVariablesGeneric.h"

using namespace chrono;

namespace {

template <class Solver>
void check_free() {
    ChVariablesGeneric a(1);
    a.GetMass()(0) = a.GetInvMass()(0) = a.Force()(0) = 1;
    ChSystemDescriptor sys;
    sys.BeginInsertion();
    sys.InsertVariables(&a);
    sys.EndInsertion();
    Solver solver;
    for (double factor : {1., 1.25, 0.5, 1.}) {
        sys.SetMassFactor(factor);
        solver.Solve(sys);
        EXPECT_NEAR(a.State()(0), 1 / factor, 1e-14);
    }
    for (double factor : {0., -1., std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity()}) {
        sys.SetMassFactor(factor);
        a.State()(0) = 17;
        EXPECT_THROW(solver.Solve(sys), std::invalid_argument);
        EXPECT_DOUBLE_EQ(a.State()(0), 17.);
    }
}

TEST(SchurMass, FreeCorrectionAndInvalidFactors) {
    check_free<ChSolverPJacobi>();
    check_free<ChSolverAPGD>();
    check_free<ChSolverBB>();
}

struct Coupled {
    ChVariablesGeneric a{1}, b{1};
    ChConstraintTwoGeneric p{&a, &b}, q{&a, &b};
    ChSystemDescriptor sys;
    Eigen::Matrix2d inv, jacobian, schur;
    Eigen::Vector2d force, bias, cfm, free, rhs, lambda, solution;

    Coupled(bool full) {
        a.GetMass()(0) = 2.;
        b.GetMass()(0) = 3.;
        a.GetInvMass()(0) = 0.5;
        b.GetInvMass()(0) = 1. / 3;
        force << 4, -3;
        bias << .25, -.4;
        cfm << .15, .05;
        jacobian << 1, -1, 1, 2;
        a.Force()(0) = force(0);
        b.Force()(0) = force(1);
        p.Get_Cq_a()(0) = jacobian(0, 0);
        p.Get_Cq_b()(0) = jacobian(0, 1);
        q.Get_Cq_a()(0) = jacobian(1, 0);
        q.Get_Cq_b()(0) = jacobian(1, 1);
        p.SetComplianceTerm(cfm(0));
        q.SetComplianceTerm(cfm(1));
        p.SetRightHandSide(bias(0));
        q.SetRightHandSide(bias(1));
        sys.BeginInsertion();
        sys.InsertVariables(&a);
        sys.InsertVariables(&b);
        sys.InsertConstraint(&p);
        sys.InsertConstraint(&q);
        sys.EndInsertion();
        if (full) {
            inv << 0.6, 0.15, 0.15, 0.35;
            ChMatrixDynamic<> external = inv;
            sys.SetMassInverse(external);
        } else {
            inv << 0.5, 0, 0, 1. / 3;
        }
    }

    void prepare(double factor) {
        sys.SetMassFactor(factor);
        p.SetLagrangeMultiplier(.2);
        q.SetLagrangeMultiplier(-.1);
        free = inv * force / factor;
        schur = jacobian * inv * jacobian.transpose() / factor;
        schur.diagonal() += cfm;
        rhs = -jacobian * free - bias;
        double det = schur(0, 0) * schur(1, 1) - schur(0, 1) * schur(1, 0);
        lambda(0) = (schur(1, 1) * rhs(0) - schur(0, 1) * rhs(1)) / det;
        lambda(1) = (schur(0, 0) * rhs(1) - schur(1, 0) * rhs(0)) / det;
        solution = free + inv * jacobian.transpose() * lambda / factor;
    }

    Eigen::Vector2d state() { return {a.State()(0), b.State()(0)}; }
    Eigen::Vector2d multipliers() { return {p.GetLagrangeMultiplier(), q.GetLagrangeMultiplier()}; }
};

TEST(SchurMass, ProductDiagonalAndIncrements) {
    for (bool full : {false, true}) {
        Coupled c(full);
        for (double factor : {1., 1.25, 0.5, 1.}) {
            SCOPED_TRACE(::testing::Message() << full << ", " << factor);
            c.prepare(factor);
            c.sys.SchurComplementUpdateConstraints(false);
            ChVectorDynamic<> rhs(2), free, product, diagonal, x(2);
            x << 0.25, -0.75;
            c.sys.SchurComplementRHS(rhs, &free);
            EXPECT_LT((free - c.free).norm(), 1e-13);
            EXPECT_LT((rhs - c.rhs).norm(), 1e-13);
            c.sys.SchurComplementProduct(product, x, &diagonal);
            EXPECT_LT((product - c.schur * x).norm(), 1e-13);
            EXPECT_LT((diagonal - c.schur.diagonal().cwiseInverse()).norm(), 1e-13);
            c.sys.SchurComplementIncrementVariables(&free);
            Eigen::Vector2d expected = c.free + c.inv * c.jacobian.transpose() * c.multipliers() / factor;
            EXPECT_LT((c.state() - expected).norm(), 1e-13);
            c.sys.SchurComplementIncrementVariables(x);
            expected += c.inv * c.jacobian.transpose() * x / factor;
            EXPECT_LT((c.state() - expected).norm(), 1e-13);
        }
    }
}

TEST(SchurMass, IncrementSkipsDisabledLeadingRow) {
    for (bool full : {false, true}) {
        Coupled c(full);
        c.p.SetDisabled(true);
        c.sys.UpdateCountsAndOffsets();
        ASSERT_EQ(c.sys.CountActiveConstraints(), 1u);
        c.prepare(1.25);
        c.sys.SchurComplementUpdateConstraints(false);
        c.a.State()(0) = 2.;
        c.b.State()(0) = -3.;
        Eigen::Vector2d expected = c.state();
        Eigen::Vector2d change = c.inv * c.jacobian.row(1).transpose() * .5 / 1.25;
        ChVectorDynamic<> packed(1), inserted(2), invalid(3);
        packed << .5;
        inserted << 17., .5;
        invalid.setZero();
        c.sys.SchurComplementIncrementVariables(packed);
        expected += change;
        EXPECT_LT((c.state() - expected).norm(), 1e-13);
        if (full) {
            EXPECT_THROW(c.sys.SchurComplementIncrementVariables(inserted), std::invalid_argument);
        } else {
            c.sys.SchurComplementIncrementVariables(inserted);
            expected += change;
        }
        EXPECT_THROW(c.sys.SchurComplementIncrementVariables(invalid), std::invalid_argument);
        EXPECT_LT((c.state() - expected).norm(), 1e-13);
    }
}

TEST(SchurMass, JacobiWarmStartPreservesMomentum) {
    ChVariablesGeneric a(1), b(1);
    a.GetMass()(0) = b.GetMass()(0) = a.GetInvMass()(0) = b.GetInvMass()(0) = 1;
    a.Force()(0) = 1;
    b.Force()(0) = 0;
    ChConstraintTwoGeneric row(&a, &b);
    row.Get_Cq_a()(0) = 1;
    row.Get_Cq_b()(0) = -1;
    ChSystemDescriptor sys;
    sys.BeginInsertion();
    sys.InsertVariables(&a);
    sys.InsertVariables(&b);
    sys.InsertConstraint(&row);
    sys.EndInsertion();
    ChSolverPJacobi solver;
    solver.SetMaxIterations(3);
    solver.SetOmega(1.);
    solver.SetTolerance(1e-10);
    row.SetLagrangeMultiplier(.25);
    for (bool warm : {false, true, true}) {
        solver.EnableWarmStart(warm);
        EXPECT_DOUBLE_EQ(solver.Solve(sys), 0.);
        EXPECT_EQ(solver.GetIterations(), warm ? 1 : 2);
        EXPECT_DOUBLE_EQ(row.GetLagrangeMultiplier(), -.5);
        EXPECT_DOUBLE_EQ(a.State()(0), .5);
        EXPECT_DOUBLE_EQ(b.State()(0), .5);
    }
}

TEST(SchurMass, JacobiReadsBothRowsBeforeIncrementing) {
    Coupled c(false);
    ChSolverPJacobi solver;
    solver.SetMaxIterations(1);
    solver.SetOmega(.4);
    for (double factor : {1.25, 0.5, 1.}) {
        for (bool warm : {false, true}) {
            c.prepare(factor);
            solver.EnableWarmStart(warm);
            Eigen::Vector2d old = warm ? c.multipliers() : Eigen::Vector2d::Zero();
            Eigen::Vector2d delta = .4 * (c.rhs - c.schur * old).cwiseQuotient(c.schur.diagonal());
            Eigen::Vector2d expected = c.free + c.inv * c.jacobian.transpose() * (old + delta) / factor;
            solver.Solve(c.sys);
            EXPECT_LT((c.state() - expected).norm(), 1e-13);
            EXPECT_LT((c.multipliers() - old - delta).norm(), 1e-13);
        }
    }
}

template <class Solver>
void check_solution(bool preconditioner) {
    Solver solver;
    solver.SetMaxIterations(100);
    solver.SetTolerance(1e-10);
    solver.EnableDiagonalPreconditioner(preconditioner);
    for (bool full : {false, true}) {
        Coupled c(full);
        for (double factor : {1., 1.25, 0.5, 1.}) {
            for (bool warm : {false, true}) {
                SCOPED_TRACE(::testing::Message() << full << ", " << factor << ", " << warm);
                c.prepare(factor);
                solver.EnableWarmStart(warm);
                solver.Solve(c.sys);
                EXPECT_LT((c.state() - c.solution).norm(), 1e-6);
                EXPECT_LT((c.multipliers() - c.lambda).norm(), 1e-6);
            }
        }
    }
}

TEST(SchurMass, APGD) {
    check_solution<ChSolverAPGD>(false);
}

TEST(SchurMass, BB) {
    check_solution<ChSolverBB>(false);
    check_solution<ChSolverBB>(true);
}

}  // namespace
