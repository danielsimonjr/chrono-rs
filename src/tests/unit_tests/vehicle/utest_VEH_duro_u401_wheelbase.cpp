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
// Regression test verifying that Duro_Vehicle::GetWheelbase() and
// U401_Vehicle::GetWheelbase() match the actual front-to-rear axle spacing
// (3.88 m and 1.72 m respectively) rather than the copy-pasted 2.3 m value.
//
// =============================================================================

#include "gtest/gtest.h"

#include "chrono_models/vehicle/duro/Duro_Vehicle.h"
#include "chrono_models/vehicle/unimog/U401_Vehicle.h"

using namespace chrono;
using namespace chrono::vehicle;

TEST(VehicleWheelbase, DuroMatchesAxleSpacing) {
    duro::Duro_Vehicle veh(true, BrakeType::SIMPLE, SteeringTypeWV::PITMAN_ARM, ChContactMethod::NSC,
                           CollisionType::NONE);
    veh.Initialize(ChCoordsys<>(ChVector3d(0, 0, 1), QUNIT));

    const double front_x = veh.GetAxle(0)->m_suspension->GetSpindlePos(LEFT).x();
    const double rear_x = veh.GetAxle(1)->m_suspension->GetSpindlePos(LEFT).x();
    const double actual_wheelbase = front_x - rear_x;

    EXPECT_NEAR(actual_wheelbase, 3.88, 1e-6);
    EXPECT_NEAR(veh.GetWheelbase(), actual_wheelbase, 1e-6);
}

TEST(VehicleWheelbase, U401MatchesAxleSpacing) {
    unimog::U401_Vehicle veh(true, BrakeType::SIMPLE, SteeringTypeWV::PITMAN_ARM, ChContactMethod::NSC,
                             CollisionType::NONE);
    veh.Initialize(ChCoordsys<>(ChVector3d(0, 0, 1), QUNIT));

    const double front_x = veh.GetAxle(0)->m_suspension->GetSpindlePos(LEFT).x();
    const double rear_x = veh.GetAxle(1)->m_suspension->GetSpindlePos(LEFT).x();
    const double actual_wheelbase = front_x - rear_x;

    EXPECT_NEAR(actual_wheelbase, 1.72, 1e-6);
    EXPECT_NEAR(veh.GetWheelbase(), actual_wheelbase, 1e-6);
}
