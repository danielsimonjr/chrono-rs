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
//
// Regression test ensuring UAZBUS_Vehicle installs rear brake models
// (1500 N*m capacity) on axle 1 and front brake models (1600 N*m capacity) on
// axle 0 for both SIMPLE and SHAFTS brake types.
//
// =============================================================================

#include "gtest/gtest.h"

#include "chrono_models/vehicle/uaz/UAZBUS_BrakeShafts.h"
#include "chrono_models/vehicle/uaz/UAZBUS_BrakeSimple.h"
#include "chrono_models/vehicle/uaz/UAZBUS_Vehicle.h"

using namespace chrono;
using namespace chrono::vehicle;
using namespace chrono::vehicle::uaz;

TEST(UAZBUSBrakes, SimpleBrakesUseRearModelOnAxle1) {
    UAZBUS_Vehicle veh(true, BrakeType::SIMPLE, SteeringTypeWV::PITMAN_ARM, ChContactMethod::NSC, CollisionType::NONE);
    veh.Initialize(ChCoordsys<>(ChVector3d(0, 0, 1), QUNIT));

    auto front_l = std::dynamic_pointer_cast<UAZBUS_BrakeSimpleFront>(veh.GetAxle(0)->m_brake_left);
    auto front_r = std::dynamic_pointer_cast<UAZBUS_BrakeSimpleFront>(veh.GetAxle(0)->m_brake_right);
    auto rear_l = std::dynamic_pointer_cast<UAZBUS_BrakeSimpleRear>(veh.GetAxle(1)->m_brake_left);
    auto rear_r = std::dynamic_pointer_cast<UAZBUS_BrakeSimpleRear>(veh.GetAxle(1)->m_brake_right);

    ASSERT_NE(front_l, nullptr);
    ASSERT_NE(front_r, nullptr);
    ASSERT_NE(rear_l, nullptr);
    ASSERT_NE(rear_r, nullptr);

    EXPECT_DOUBLE_EQ(front_l->GetMaxBrakingTorque(), 1600.0);
    EXPECT_DOUBLE_EQ(front_r->GetMaxBrakingTorque(), 1600.0);
    EXPECT_DOUBLE_EQ(rear_l->GetMaxBrakingTorque(), 1500.0);
    EXPECT_DOUBLE_EQ(rear_r->GetMaxBrakingTorque(), 1500.0);
}

TEST(UAZBUSBrakes, ShaftsBrakesUseRearModelOnAxle1) {
    UAZBUS_Vehicle veh(true, BrakeType::SHAFTS, SteeringTypeWV::PITMAN_ARM, ChContactMethod::NSC, CollisionType::NONE);
    veh.Initialize(ChCoordsys<>(ChVector3d(0, 0, 1), QUNIT));

    auto front_l = std::dynamic_pointer_cast<UAZBUS_BrakeShaftsFront>(veh.GetAxle(0)->m_brake_left);
    auto front_r = std::dynamic_pointer_cast<UAZBUS_BrakeShaftsFront>(veh.GetAxle(0)->m_brake_right);
    auto rear_l = std::dynamic_pointer_cast<UAZBUS_BrakeShaftsRear>(veh.GetAxle(1)->m_brake_left);
    auto rear_r = std::dynamic_pointer_cast<UAZBUS_BrakeShaftsRear>(veh.GetAxle(1)->m_brake_right);

    ASSERT_NE(front_l, nullptr);
    ASSERT_NE(front_r, nullptr);
    ASSERT_NE(rear_l, nullptr);
    ASSERT_NE(rear_r, nullptr);

    EXPECT_DOUBLE_EQ(front_l->GetMaxBrakingTorque(), 1600.0);
    EXPECT_DOUBLE_EQ(front_r->GetMaxBrakingTorque(), 1600.0);
    EXPECT_DOUBLE_EQ(rear_l->GetMaxBrakingTorque(), 1500.0);
    EXPECT_DOUBLE_EQ(rear_r->GetMaxBrakingTorque(), 1500.0);
}
