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

#include "chrono/fea/multiphysics/ChFEModelThermal.h"
#include "chrono/fea/multiphysics/ChLinkFieldNode.h"
#include "chrono/fea/multiphysics/ChNodeFEAfieldXYZ.h"

using namespace chrono;
using namespace chrono::fea;

namespace {

TEST(LinkField, FieldFieldViolationSubtractsOffsetAndMatchesIntLoadConstraintC) {
    auto field = chrono_types::make_shared<ChFieldTemperature>();
    auto n1 = chrono_types::make_shared<ChNodeFEAfieldXYZ>(ChVector3d(0, 0, 0));
    auto n2 = chrono_types::make_shared<ChNodeFEAfieldXYZ>(ChVector3d(1, 0, 0));
    field->AddNode(n1);
    field->AddNode(n2);

    // ChFieldTemperature is a first-order field (state stored in StateDt()(0)).
    // Satisfy state1 - state2 = offset (350 - 300 = 50).
    field->GetNodeDataPointer(n1)->StateDt()(0) = 350.0;
    field->GetNodeDataPointer(n2)->StateDt()(0) = 300.0;

    ChLinkFieldField link;
    link.Initialize(n1, field, n2, field);
    link.SetOffset(50.0);
    link.Update(0.0, UpdateFlags::UPDATE_ALL);

    ChVectorDynamic<> C = link.GetConstraintViolation();
    ASSERT_EQ(C.size(), 1);
    EXPECT_NEAR(C(0), 0.0, 1e-12);

    // Perturb state1 by +7.5 -> violation must match IntLoadConstraint_C (+7.5).
    field->GetNodeDataPointer(n1)->StateDt()(0) = 357.5;
    C = link.GetConstraintViolation();
    EXPECT_NEAR(C(0), 7.5, 1e-12);

    ChVectorDynamic<> Qc(1);
    Qc.setZero();
    link.IntLoadConstraint_C(0, Qc, 1.0, 1.0, false, 1e6);
    EXPECT_NEAR(C(0), Qc(0), 1e-12);
}

TEST(LinkField, ReactionOnNodeMatchesAppliedCqTLSign) {
    auto field = chrono_types::make_shared<ChFieldTemperature>();
    auto n1 = chrono_types::make_shared<ChNodeFEAfieldXYZ>(ChVector3d(0, 0, 0));
    auto n2 = chrono_types::make_shared<ChNodeFEAfieldXYZ>(ChVector3d(1, 0, 0));
    field->AddNode(n1);
    field->AddNode(n2);

    ChLinkField link1;
    link1.Initialize(n1, field);
    link1.LoadConstraintJacobians();
    ChVectorDynamic<> L(1);
    L(0) = 12.5;
    link1.IntStateScatterReactions(0, L);

    // Residual contribution R += Cq^T * L with Cq = +1 adds +12.5 to node 1,
    // matching ChLinkFieldField::GetReactionOnNode1() = +react.
    ChLinkFieldField link12;
    link12.Initialize(n1, field, n2, field);
    link12.LoadConstraintJacobians();
    link12.IntStateScatterReactions(0, L);

    EXPECT_DOUBLE_EQ(link12.GetReactionOnNode1(), 12.5);
    EXPECT_DOUBLE_EQ(link12.GetReactionOnNode2(), -12.5);
    EXPECT_DOUBLE_EQ(link1.GetReactionOnNode(), 12.5);
}

}  // namespace
