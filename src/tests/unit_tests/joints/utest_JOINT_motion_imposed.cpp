// =============================================================================
// PROJECT CHRONO - http://projectchrono.org
//
// Use of this source code is governed by a BSD-style license that can be found
// in the LICENSE file at the top level of the distribution.
// =============================================================================

#include "gtest/gtest.h"

#include "chrono/functions/ChFunctionConst.h"
#include "chrono/functions/ChFunctionPositionXYZFunctions.h"
#include "chrono/functions/ChFunctionRamp.h"
#include "chrono/functions/ChFunctionRotationABCFunctions.h"
#include "chrono/physics/ChLinkMotionImposed.h"
#include "chrono/physics/ChSystemNSC.h"

using namespace chrono;

namespace {

constexpr double tol = 1e-12;

// Reconstruct the mixed-basis residual from the public marker wrenches.
// Cq^T L stores world forces and body-local moments about the mass centers.
void CheckLoads(ChLinkMateGeneric& mate, const ChVectorDynamic<>& multipliers) {
    ChPhysicsItem& item = mate;
    ChVectorDynamic<> residual(12);
    residual.setZero();
    item.IntLoadResidual_CqL(0, residual, multipliers, 1.0);
    auto check = [&](const ChBodyFrame& body, const ChFramed& frame, const ChWrenchd& reaction, int offset) {
        const auto force = frame.TransformDirectionLocalToParent(reaction.force);
        const auto moment = frame.TransformDirectionLocalToParent(reaction.torque) +
                            Vcross(frame.GetPos() - body.GetPos(), force);
        const auto torque = body.TransformDirectionParentToLocal(moment);
        for (int i = 0; i < 3; ++i) {
            EXPECT_NEAR(force[i], residual(offset + i), tol);
            EXPECT_NEAR(torque[i], residual(offset + 3 + i), tol);
        }
    };
    check(*mate.GetBody1(), mate.GetFrame1Abs(), mate.GetReaction1(), 0);
    check(*mate.GetBody2(), mate.GetFrame2Abs(), mate.GetReaction2(), 6);
}

void CheckMate(bool imposed, bool rotated, bool rotation_rows, bool zero_motion = false) {
    ChSystemNSC sys;
    auto a = chrono_types::make_shared<ChBody>();
    auto b = chrono_types::make_shared<ChBody>();
    a->SetPos({0.2, 0, 0});
    ChFramed first;
    ChFramed second;
    if (rotated) {
        a->SetRot(QuatFromAngleY(0.4));
        b->SetRot(QuatFromAngleX(-0.3));
        first = ChFramed({0.06, -0.1, 0.12}, QuatFromAngleZ(0.7));
        second = ChFramed({0, 0.08, -0.15}, QuatFromAngleY(-0.2));
    }
    sys.AddBody(a);
    sys.AddBody(b);
    std::shared_ptr<ChLinkMateGeneric> mate;
    if (imposed) {
        auto link = chrono_types::make_shared<ChLinkMotionImposed>();
        auto position = chrono_types::make_shared<ChFunctionPositionXYZFunctions>();
        position->SetFunctionX(chrono_types::make_shared<ChFunctionConst>(zero_motion ? 0.0 : 0.2));
        if (rotated && !zero_motion) {
            position->SetFunctionZ(chrono_types::make_shared<ChFunctionRamp>(0.15, -0.2));
            auto rotation = chrono_types::make_shared<ChFunctionRotationABCFunctions>();
            rotation->SetFunctionAngleA(chrono_types::make_shared<ChFunctionRamp>(0.2, 0.5));
            link->SetRotationFunction(rotation);
        }
        link->SetPositionFunction(position);
        mate = link;
    } else {
        mate = chrono_types::make_shared<ChLinkMateGeneric>();
    }
    mate->SetConstrainedCoords(true, true, true, rotation_rows, rotation_rows, rotation_rows);
    mate->Initialize(a, b, true, first, second);
    sys.AddLink(mate);
    sys.Setup();
    a->Variables().SetOffset(0);
    b->Variables().SetOffset(6);
    sys.Update(0.25);

    ChPhysicsItem& item = *mate;
    ChVectorDynamic<> multipliers(mate->GetNumConstraints());
    multipliers.setZero();
    multipliers(1) = -10;
    if (rotated && rotation_rows)
        multipliers.tail(3) << -4, 5, 6;
    item.IntStateScatterReactions(0, multipliers);
    CheckLoads(*mate, multipliers);
    if (imposed && !rotated) {
        // Coincident frames at x = 0.2. The force already accounts for the full 2 Nm about B.
        EXPECT_NEAR(mate->GetReaction1().force.y(), -10, tol);
        EXPECT_NEAR(mate->GetReaction2().force.y(), 10, tol);
        EXPECT_NEAR(mate->GetReaction1().torque.Length(), 0, tol);
        EXPECT_NEAR(mate->GetReaction2().torque.Length(), 0, tol);
    }

    // Change the load to ensure the descriptor path does not return the cached wrench.
    multipliers(0) = 3;
    for (int i = 0; i < multipliers.size(); ++i)
        mate->GetLinkMask().GetConstraint(i).SetLagrangeMultiplier(multipliers(i) / 2);
    item.ConstraintsFetch_react(2);
    CheckLoads(*mate, multipliers);
    mate->SetDisabled(true);
    item.ConstraintsFetch_react(2);
    CheckLoads(*mate, multipliers);
    mate->SetDisabled(false);
    item.ConstraintsFetch_react(2);
    mate->SetDisabled(true);
    item.IntStateScatterReactions(0, multipliers);
    CheckLoads(*mate, multipliers);
}

TEST(MotionImposed, CoincidentMarkers) {
    CheckMate(true, false, true);
}

TEST(MotionImposed, RotatedOffsetMarkers) {
    CheckMate(true, true, true);
    CheckMate(true, true, false);
}

TEST(MotionImposed, ZeroMotion) {
    CheckMate(true, true, true, true);
}

TEST(MotionImposed, OrdinaryMate) {
    CheckMate(false, true, true);
}

}  // namespace
