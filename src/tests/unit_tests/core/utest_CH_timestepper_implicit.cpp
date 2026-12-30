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

#include <vector>

#include "gtest/gtest.h"

#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChLinkLock.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/timestepper/ChTimestepperImplicit.h"

using namespace chrono;

namespace {

// Observe the exact vectors sent to the solver without relying on the convergence
// behavior of a particular iterative solver or on the sign of a pendulum reaction.
class CorrectionTrace : public ChSystemNSC {
  public:
    std::vector<ChVectorDynamic<>> seeds;
    std::vector<ChVectorDynamic<>> corrections;
    ChVectorDynamic<> reactions;

    bool StateSolveCorrection(ChStateDelta& dv,
                              ChVectorDynamic<>& dl,
                              const ChVectorDynamic<>& r,
                              const ChVectorDynamic<>& qc,
                              double ca,
                              double cv,
                              double cx,
                              const ChState& x,
                              const ChStateDelta& v,
                              double t,
                              bool scatter,
                              UpdateFlags flags,
                              bool setup,
                              bool analyze) override {
        seeds.push_back(dl);
        bool ok = ChSystemNSC::StateSolveCorrection(dv, dl, r, qc, ca, cv, cx, x, v, t, scatter, flags, setup, analyze);
        corrections.push_back(dl);
        return ok;
    }

    void StateScatterReactions(const ChVectorDynamic<>& l) override {
        reactions = l;
        ChSystemNSC::StateScatterReactions(l);
    }
};

void CheckWarmStart(ChTimestepper::Type type) {
    CorrectionTrace sys;
    sys.SetSolverType(ChSolver::Type::SPARSE_LU);
    sys.SetGravitationalAcceleration(ChVector3d(0, -9.81, 0));
    auto ground = chrono_types::make_shared<ChBody>();
    ground->SetFixed(true);
    sys.Add(ground);
    auto bob = chrono_types::make_shared<ChBody>();
    bob->SetMass(1);
    bob->SetPos(ChVector3d(1, 0, 0));
    sys.Add(bob);
    auto joint = chrono_types::make_shared<ChLinkLockRevolute>();
    joint->Initialize(ground, bob, ChFrame<>(VNULL, QUNIT));
    sys.AddLink(joint);
    sys.SetTimestepperType(type);
    auto stepper = std::dynamic_pointer_cast<ChTimestepperImplicit>(sys.GetTimestepper());
    ASSERT_TRUE(stepper);
    stepper->SetAbsTolerances(1e-12);
    stepper->SetMaxIters(12);

    for (double dt : {0.01, 0.005}) {
        SCOPED_TRACE(dt);
        sys.seeds.clear();
        sys.corrections.clear();
        ASSERT_TRUE(sys.DoStepDynamics(dt));
        ASSERT_GE(sys.seeds.size(), 2u);
        ASSERT_EQ(sys.corrections.size(), sys.seeds.size());
        EXPECT_TRUE(sys.seeds.front().isZero(0));
        EXPECT_GT(sys.corrections.front().norm(), 0);
        for (size_t i = 1; i < sys.seeds.size(); ++i)
            EXPECT_TRUE(sys.seeds[i].isApprox(sys.corrections[i - 1], 1e-13));

        // Both methods scatter a mean force. The trapezoidal method halves
        // its accumulated force at the end to account for the zero old load.
        ChVectorDynamic<> sum = ChVectorDynamic<>::Zero(5);
        for (const auto& correction : sys.corrections)
            sum += correction;
        ASSERT_EQ(sys.reactions.size(), sum.size());
        EXPECT_TRUE(sys.reactions.isApprox(sum / dt, 1e-12));
    }
}

TEST(ImplicitCorrection, EulerKeepsImpulseUnits) {
    CheckWarmStart(ChTimestepper::Type::EULER_IMPLICIT);
}

TEST(ImplicitCorrection, TrapezoidalKeepsImpulseUnits) {
    CheckWarmStart(ChTimestepper::Type::TRAPEZOIDAL);
}

}  // namespace
