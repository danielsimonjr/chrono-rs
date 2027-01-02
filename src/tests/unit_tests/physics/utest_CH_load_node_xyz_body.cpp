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

#include "chrono/fea/ChNodeFEAxyz.h"
#include "chrono/fea/ChNodeFEAxyzD.h"
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChLoadsNodeXYZ.h"

using namespace chrono;
using namespace chrono::fea;

namespace {

TEST(LoadNodeXYZBody, PlainXYZNodeMatchesStateAndNullEvaluations) {
    auto node = chrono_types::make_shared<ChNodeFEAxyz>(ChVector3d(1.5, 0.2, -0.3));
    node->SetPosDt(ChVector3d(0.1, -0.2, 0.3));

    auto body = chrono_types::make_shared<ChBody>();
    body->SetPos(ChVector3d(0.5, -0.1, 0.2));
    body->SetRot(QuatFromAngleAxis(0.4, ChVector3d(0, 0, 1)));
    body->SetPosDt(ChVector3d(-0.05, 0.1, 0.02));
    body->SetAngVelLocal(ChVector3d(0.1, -0.15, 0.2));

    auto load = chrono_types::make_shared<ChLoadNodeXYZBodySpring>(node, body, 100.0, 5.0, 0.5);
    load->SetApplicationFrameB(ChFrame<>(ChVector3d(0.2, 0.3, -0.1)));

    ChLoadBase& base = *load;
    base.ComputeQ(nullptr, nullptr);
    ChVectorDynamic<> Q_direct = load->load_Q;
    ASSERT_EQ(Q_direct.size(), 9);

    ChState state_x(base.LoadGetNumCoordsPosLevel(), nullptr);
    ChStateDelta state_w(base.LoadGetNumCoordsVelLevel(), nullptr);
    base.LoadGetStateBlock_x(state_x);
    base.LoadGetStateBlock_w(state_w);

    base.ComputeQ(&state_x, &state_w);
    EXPECT_NEAR((load->load_Q - Q_direct).norm(), 0.0, 1e-12);
}

TEST(LoadNodeXYZBody, GradientNodeUsesTrueBodyOffsetsInStateAndQ) {
    auto node = chrono_types::make_shared<ChNodeFEAxyzD>(ChVector3d(1.5, 0.2, -0.3), ChVector3d(0.0, 1.0, 0.0));
    node->SetPosDt(ChVector3d(0.1, -0.2, 0.3));
    node->SetSlope1Dt(ChVector3d(0.4, -0.5, 0.6));

    auto body = chrono_types::make_shared<ChBody>();
    body->SetPos(ChVector3d(0.5, -0.1, 0.2));
    body->SetRot(QuatFromAngleAxis(0.4, ChVector3d(0, 0, 1)));
    body->SetPosDt(ChVector3d(-0.05, 0.1, 0.02));
    body->SetAngVelLocal(ChVector3d(0.1, -0.15, 0.2));

    // Reference plain 3-DOF node at the exact same position and velocity
    auto ref_node = chrono_types::make_shared<ChNodeFEAxyz>(node->GetPos());
    ref_node->SetPosDt(node->GetPosDt());
    auto ref_load = chrono_types::make_shared<ChLoadNodeXYZBodySpring>(ref_node, body, 100.0, 5.0, 0.5);
    ref_load->SetApplicationFrameB(ChFrame<>(ChVector3d(0.2, 0.3, -0.1)));
    static_cast<ChLoadBase&>(*ref_load).ComputeQ(nullptr, nullptr);
    const ChVectorDynamic<> Q_ref = ref_load->load_Q;
    ASSERT_EQ(Q_ref.size(), 9);
    ASSERT_GT(Q_ref.segment(0, 3).norm(), 1.0);
    ASSERT_GT(Q_ref.segment(6, 3).norm(), 0.1);

    auto load = chrono_types::make_shared<ChLoadNodeXYZBodySpring>(node, body, 100.0, 5.0, 0.5);
    load->SetApplicationFrameB(ChFrame<>(ChVector3d(0.2, 0.3, -0.1)));
    ChLoadBase& base = *load;
    ASSERT_EQ(base.LoadGetNumCoordsPosLevel(), 13);
    ASSERT_EQ(base.LoadGetNumCoordsVelLevel(), 12);

    // Direct evaluation (nullptr state_x/state_w)
    base.ComputeQ(nullptr, nullptr);
    ASSERT_EQ(load->load_Q.size(), 12);
    EXPECT_NEAR((load->load_Q.segment(0, 3) - Q_ref.segment(0, 3)).norm(), 0.0, 1e-12);
    EXPECT_NEAR(load->load_Q.segment(3, 3).norm(), 0.0, 1e-12);
    EXPECT_NEAR((load->load_Q.segment(6, 3) - Q_ref.segment(3, 3)).norm(), 0.0, 1e-12);
    EXPECT_NEAR((load->load_Q.segment(9, 3) - Q_ref.segment(6, 3)).norm(), 0.0, 1e-12);

    // Explicit state_x/state_w evaluation (as used by finite-difference Jacobian computation)
    ChState state_x(base.LoadGetNumCoordsPosLevel(), nullptr);
    ChStateDelta state_w(base.LoadGetNumCoordsVelLevel(), nullptr);
    base.LoadGetStateBlock_x(state_x);
    base.LoadGetStateBlock_w(state_w);

    base.ComputeQ(&state_x, &state_w);
    EXPECT_NEAR((load->load_Q.segment(0, 3) - Q_ref.segment(0, 3)).norm(), 0.0, 1e-12);
    EXPECT_NEAR(load->load_Q.segment(3, 3).norm(), 0.0, 1e-12);
    EXPECT_NEAR((load->load_Q.segment(6, 3) - Q_ref.segment(3, 3)).norm(), 0.0, 1e-12);
    EXPECT_NEAR((load->load_Q.segment(9, 3) - Q_ref.segment(6, 3)).norm(), 0.0, 1e-12);
}

}  // namespace
