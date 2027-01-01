// =============================================================================
// PROJECT CHRONO - http://projectchrono.org
//
// Use of this source code is governed by a BSD-style license that can be found
// in the LICENSE file at the top level of the distribution and at
// http://projectchrono.org/license-chrono.txt.
//
// =============================================================================

#include <limits>
#include <stdexcept>

#include "gtest/gtest.h"

#include "chrono/physics/ChLinkMate.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/solver/ChConstraintTwoGeneric.h"
#include "chrono/solver/ChIterativeSolverLS.h"
#include "chrono/solver/ChVariablesGeneric.h"

using namespace chrono;

namespace {

// Two unit masses and one bilateral row. The constraint-only right hand
// side makes the first BiCGSTAB denominator zero, despite a full-rank matrix.
class IterativeSolverLS : public ::testing::Test {
  protected:
    ChVariablesGeneric a{1};
    ChVariablesGeneric b{1};
    ChConstraintTwoGeneric row{&a, &b};
    ChSystemDescriptor sys;

    void SetUp() override {
        for (auto v : {&a, &b}) {
            v->GetMass()(0, 0) = 1;
            v->GetInvMass()(0, 0) = 1;
            v->Force()(0) = 0;
        }
        a.State()(0) = 7;
        b.State()(0) = -3;
        row.Get_Cq_a()(0) = 1;
        row.Get_Cq_b()(0) = -1;
        row.SetRightHandSide(1);
        row.SetLagrangeMultiplier(5);
        sys.BeginInsertion();
        sys.InsertVariables(&a);
        sys.InsertVariables(&b);
        sys.InsertConstraint(&row);
        sys.EndInsertion();
    }

    void CheckUnchanged() {
        EXPECT_EQ(a.State()(0), 7);
        EXPECT_EQ(b.State()(0), -3);
        EXPECT_EQ(row.GetLagrangeMultiplier(), 5);
    }
};

// Exercise the shared scatter policy independently of Eigen's breakdown handling.
class TrialSolver : public ChSolverBiCGSTAB {
  public:
    double last = 4;
    bool converged = false;

  private:
    bool SolveProblem() override {
        m_sol.resize(3);
        m_sol << 2, -1, last;
        return converged;
    }
};

TEST_F(IterativeSolverLS, RejectsInvalidMultiplierBeforeScatteringVariables) {
    TrialSolver solver;
    ASSERT_TRUE(solver.Setup(sys, true));
    for (bool status : {false, true}) {
        solver.converged = status;
        for (double value : {std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity()}) {
            solver.last = value;
            EXPECT_THROW(solver.Solve(sys), std::runtime_error);
            CheckUnchanged();
        }
    }
}

TEST_F(IterativeSolverLS, FiniteIterationLimitStillScatters) {
    TrialSolver solver;
    ASSERT_TRUE(solver.Setup(sys, true));
    EXPECT_EQ(solver.Solve(sys), 0);
    EXPECT_EQ(a.State()(0), 2);
    EXPECT_EQ(b.State()(0), -1);
    EXPECT_EQ(row.GetLagrangeMultiplier(), -4);
}

TEST_F(IterativeSolverLS, ConstraintOnlyRightHandSide) {
    ChSolverBiCGSTAB solver;
    ASSERT_TRUE(solver.Setup(sys, true));
    EXPECT_THROW(solver.Solve(sys), std::runtime_error);
    CheckUnchanged();

    ChSolverGMRES control;
    ASSERT_TRUE(control.Setup(sys, true));
    ASSERT_EQ(control.Solve(sys), 1);
    EXPECT_NEAR(a.State()(0), -0.5, 1e-13);
    EXPECT_NEAR(b.State()(0), 0.5, 1e-13);
    EXPECT_NEAR(row.GetLagrangeMultiplier(), -0.5, 1e-13);
}

// Count the actual calls through ChSystem without changing the solver.
class TracedBiCGSTAB : public ChSolverBiCGSTAB {
  public:
    int calls = 0;
    double Solve(ChSystemDescriptor& d) override {
        ++calls;
        return ChSolverBiCGSTAB::Solve(d);
    }
};

struct FixedPair {
    ChSystemSMC sys;
    std::shared_ptr<ChBody> a = chrono_types::make_shared<ChBody>();
    std::shared_ptr<ChBody> b = chrono_types::make_shared<ChBody>();
    std::shared_ptr<TracedBiCGSTAB> solver = chrono_types::make_shared<TracedBiCGSTAB>();

    FixedPair(ChTimestepper::Type stepper, bool moving_b) {
        sys.SetGravitationalAcceleration(VNULL);
        b->SetMass(2);
        b->SetPos({1, 0, 0});
        a->SetPosDt({0.1, 0.2, 0.3});
        if (moving_b) {
            b->SetPosDt({-0.1, 0.25, 0.05});
            solver->EnableDiagonalPreconditioner(false);
            solver->SetMaxIterations(100);
            solver->SetTolerance(1e-13);
        }
        sys.AddBody(a);
        sys.AddBody(b);
        auto link = chrono_types::make_shared<ChLinkMateFix>();
        link->Initialize(a, b);
        sys.AddLink(link);
        sys.SetTimestepperType(stepper);
        sys.SetSolver(solver);
    }

    void CheckState(FixedPair& other) {
        EXPECT_EQ(sys.GetChTime(), other.sys.GetChTime());
        EXPECT_EQ(sys.GetTimestepper()->GetTime(), other.sys.GetTimestepper()->GetTime());
        ChState x, ref_x;
        ChStateDelta v, ref_v, acc, ref_acc;
        double time;
        sys.StateSetup(x, v, acc);
        other.sys.StateSetup(ref_x, ref_v, ref_acc);
        sys.StateGather(x, v, time);
        other.sys.StateGather(ref_x, ref_v, time);
        sys.StateGatherAcceleration(acc);
        other.sys.StateGatherAcceleration(ref_acc);
        ChVectorDynamic<> reactions(6), ref_reactions(6);
        sys.StateGatherReactions(reactions);
        other.sys.StateGatherReactions(ref_reactions);
        EXPECT_TRUE(x.isApprox(ref_x, 1e-13));
        EXPECT_TRUE(v.isApprox(ref_v, 1e-13));
        EXPECT_TRUE(acc.isApprox(ref_acc, 1e-13));
        EXPECT_TRUE(reactions.isApprox(ref_reactions, 1e-13));
    }
};

void CheckFailure(ChTimestepper::Type stepper, bool projection) {
    FixedPair model(stepper, projection);
    FixedPair reference(stepper, projection);
    reference.sys.Setup();
    ASSERT_THROW(model.sys.DoStepDynamics(0.001), std::runtime_error);
    EXPECT_EQ(model.solver->calls, projection ? 2 : 1);
    model.CheckState(reference);

    model.sys.SetSolverType(ChSolver::Type::GMRES);
    reference.sys.SetSolverType(ChSolver::Type::GMRES);
    ASSERT_EQ(reference.sys.DoStepDynamics(0.001), 1);
    ASSERT_EQ(model.sys.DoStepDynamics(0.001), 1);
    EXPECT_EQ(model.sys.GetChTime(), 0.001);
    model.CheckState(reference);
}

TEST(IterativeSolverDynamics, FailedVelocitySolve) {
    CheckFailure(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED, false);
    CheckFailure(ChTimestepper::Type::EULER_IMPLICIT_PROJECTED, false);
}

TEST(IterativeSolverDynamics, FailedProjectionAfterSuccessfulVelocitySolve) {
    CheckFailure(ChTimestepper::Type::EULER_IMPLICIT_PROJECTED, true);
}

TEST(IterativeSolverDynamics, FiniteVelocityAndStationaryProjection) {
    FixedPair moving(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED, true);
    ASSERT_EQ(moving.sys.DoStepDynamics(0.001), 1);
    EXPECT_NEAR(moving.a->GetPos().x(), -0.001 / 30, 1e-14);
    EXPECT_NEAR(moving.a->GetPosDt().y(), 0.225, 1e-13);

    FixedPair still(ChTimestepper::Type::EULER_IMPLICIT_PROJECTED, false);
    still.a->SetPosDt(VNULL);
    ASSERT_EQ(still.sys.DoStepDynamics(0.001), 1);
    EXPECT_EQ(still.solver->calls, 2);
    EXPECT_EQ(still.a->GetPos(), VNULL);
    EXPECT_EQ(still.b->GetPos(), ChVector3d(1, 0, 0));
}

TEST(IterativeSolverDynamics, PreservePriorStepOnProjectionFailure) {
    class FailProjection : public ChSolverGMRES {
      public:
        double Solve(ChSystemDescriptor& d) override {
            if (++calls == 2)
                throw std::runtime_error("injected projection failure");
            return ChSolverGMRES::Solve(d);
        }
        int calls = 0;
    };
    FixedPair model(ChTimestepper::Type::EULER_IMPLICIT_PROJECTED, true);
    FixedPair reference(ChTimestepper::Type::EULER_IMPLICIT_PROJECTED, true);
    for (auto pair : {&model, &reference}) {
        pair->sys.SetSolverType(ChSolver::Type::GMRES);
        ASSERT_EQ(pair->sys.DoStepDynamics(0.001), 1);
        ChVectorDynamic<> reactions(6);
        pair->sys.StateGatherReactions(reactions);
        ASSERT_GT(reactions.norm(), 1);
        ASSERT_GT(pair->a->GetPosDt2().Length(), 1);
    }
    auto solver = chrono_types::make_shared<FailProjection>();
    model.sys.SetSolver(solver);
    ASSERT_THROW(model.sys.DoStepDynamics(0.001), std::runtime_error);
    ASSERT_EQ(solver->calls, 2);
    model.CheckState(reference);
}

}  // namespace
