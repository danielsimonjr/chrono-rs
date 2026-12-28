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

#include "gtest/gtest.h"

#include "chrono/fea/ChContactSurfaceSegmentSet.h"
#include "chrono/solver/ChKRMBlock.h"
#include "chrono/solver/ChSystemDescriptor.h"

using namespace chrono;
using namespace chrono::fea;

namespace {

template <class Base>
class Segment : public Base {
  public:
    using Base::Base;

    void CheckVariables(int width) {
        ASSERT_EQ(this->m_contactable_variables.size(), 2u);
        for (int i : {0, 1}) {
            auto& variables = this->GetNode(i)->Variables();
            ASSERT_EQ(this->m_contactable_variables[i], &variables);
        }
        ChKRMBlock block;
        block.SetVariables(this->m_contactable_variables);
        block.GetMatrix().setZero();
        block.GetMatrix()(0, 0) = 2;
        block.GetMatrix()(width, width) = 7;
        for (bool fixed : {false, true}) {
            this->GetNode(0)->SetFixed(fixed);
            ChSystemDescriptor descriptor;
            descriptor.BeginInsertion();
            for (auto* var : this->m_contactable_variables)
                descriptor.InsertVariables(var);
            descriptor.InsertKRMBlock(&block);
            descriptor.EndInsertion();
            descriptor.SetMassFactor(0);
            const int second = fixed ? 0 : width;
            ASSERT_EQ(descriptor.CountActiveVariables(), second + width);
            ASSERT_EQ(this->GetNode(1)->Variables().GetOffset(), second);
            if (!fixed)
                ASSERT_EQ(this->GetNode(0)->Variables().GetOffset(), 0);
            ChVectorDynamic<> result;
            descriptor.SystemProduct(result, ChVectorDynamic<>::Ones(second + width));
            ChVectorDynamic<> expected = ChVectorDynamic<>::Zero(second + width);
            if (!fixed)
                expected(0) = 2;
            expected(second) = 7;
            EXPECT_EQ((result - expected).norm(), 0);
        }
        this->GetNode(0)->SetFixed(false);
    }
};

template <class Base, class Node>
void CheckEndpoints(int width) {
    using Pair = std::array<std::shared_ptr<Node>, 2>;
    Pair nodes{chrono_types::make_shared<Node>(), chrono_types::make_shared<Node>()};
    Pair replacement{chrono_types::make_shared<Node>(), chrono_types::make_shared<Node>()};
    Segment<Base> pointers(nodes[0], nodes[1]);
    Segment<Base> array(nodes);
    for (auto* segment : {&pointers, &array}) {
        segment->CheckVariables(width);
        segment->SetNodeOwnership(ChVector2b(true, false));
        for (const auto& pair : {replacement, Pair{nodes[1], nodes[0]}, nodes}) {
            segment->SetNodes(pair);
            EXPECT_EQ(segment->GetNode(0), pair[0]);
            EXPECT_EQ(segment->GetNode(1), pair[1]);
            EXPECT_TRUE(segment->OwnsNode(0));
            EXPECT_FALSE(segment->OwnsNode(1));
            segment->CheckVariables(width);
        }
    }
}

TEST(ContactSegments, TranslationVariables) {
    CheckEndpoints<ChContactSegmentXYZ, ChNodeFEAxyz>(3);
}

TEST(ContactSegments, RotationVariables) {
    CheckEndpoints<ChContactSegmentXYZRot, ChNodeFEAxyzrot>(6);
}

TEST(ContactSegments, TrialStateAndGeneralizedForces) {
    auto a = chrono_types::make_shared<ChNodeFEAxyzrot>();
    auto b = chrono_types::make_shared<ChNodeFEAxyzrot>(ChFrame<>(2 * VECT_X, QUNIT));
    a->NodeSetOffsetVelLevel(2);
    b->NodeSetOffsetVelLevel(8);
    b->SetPosDt(4 * VECT_Y);
    ChContactSegmentXYZRot segment(a, b);
    ChState x(14, nullptr);
    ChStateDelta w(12, nullptr);
    for (bool rotate : {false, true}) {
        if (rotate) {
            a->SetRot(QuatFromAngleZ(0.3));
            b->SetRot(QuatFromAngleX(-0.5));
            a->SetAngVelLocal(7 * VECT_Z);
            b->SetAngVelLocal(-2 * VECT_X);
        }
        segment.ContactableGetStateBlockPosLevel(x);
        segment.ContactableGetStateBlockVelLevel(w);
        for (double u : {0., 0.25, 0.5, 1.}) {
            const ChVector3d point = (2 * u) * VECT_X;
            EXPECT_NEAR((segment.GetContactPoint(point, x) - point).Length(), 0., 1e-12);
            const auto speed = segment.GetContactPointSpeed(point, x, w);
            EXPECT_NEAR((speed - segment.GetContactPointSpeed(point)).Length(), 0., 1e-12);
            EXPECT_NEAR((speed - (4 * u) * VECT_Y).Length(), 0., 1e-12);
            ChVectorDynamic<> q = ChVectorDynamic<>::Constant(16, 42);
            for (const auto& torque : {VECT_Y, VNULL}) {
                segment.ContactComputeQ(8 * VECT_Y, torque, point, x, q, 2);
                ChVectorDynamic<> r = ChVectorDynamic<>::Zero(16);
                segment.ContactForceLoadResidual_F(8 * VECT_Y, torque, point, r);
                EXPECT_NEAR((r.segment(2, 12) - q.segment(2, 12)).norm(), 0., 1e-12);
                // Force is in world coordinates. Torque is local to each node.
                for (int i : {0, 1}) {
                    auto moment = (i ? u : 1 - u) * segment.GetNode(i)->GetRot().RotateBack(torque);
                    EXPECT_NEAR((q.segment(5 + 6 * i, 3) - moment.eigen()).norm(), 0., 1e-12);
                }
                EXPECT_NEAR(q(3), 8 * (1 - u), 1e-12);
                EXPECT_NEAR(q(9), 8 * u, 1e-12);
                for (int index : {0, 1, 14, 15})
                    EXPECT_EQ(q(index), 42.);
            }
        }
    }
}

}  // namespace
