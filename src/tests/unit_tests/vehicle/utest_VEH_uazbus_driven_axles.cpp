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
// Regression test ensuring UAZBUS_Vehicle::Initialize connects its 4WD
// driveline to axles {0, 1} rather than {1, 1}.
//
// =============================================================================

#include <vector>

#include "gtest/gtest.h"

#include "chrono_models/vehicle/uaz/UAZBUS_Vehicle.h"

using namespace chrono;
using namespace chrono::vehicle;
using namespace chrono::vehicle::uaz;

TEST(UAZBUSDriveline, DrivenAxlesIncludeFrontAndRear) {
    UAZBUS_Vehicle veh(true, BrakeType::SIMPLE, SteeringTypeWV::PITMAN_ARM, ChContactMethod::NSC, CollisionType::NONE);
    veh.Initialize(ChCoordsys<>(ChVector3d(0, 0, 1), QUNIT));

    const auto& driven = veh.GetDriveline()->GetDrivenAxleIndexes();
    ASSERT_EQ(driven.size(), 2u);
    EXPECT_EQ(driven[0], 0);
    EXPECT_EQ(driven[1], 1);
}
