// =============================================================================
// PROJECT CHRONO - http://projectchrono.org
//
// Copyright (c) 2026 projectchrono.org
// All rights reserved.
//
// Use of this source code is governed by a BSD-style license that can be found
// in the LICENSE file at the top level of the distribution and at
// http://projectchrono.org/license-chrono.txt.
// =============================================================================
//
// Regression test for ChTrackDrivelineBDS::CombineDriverInputs clamping
// combined braking and steering commands to [0, 1] (issue #988).
//
// =============================================================================

#include "gtest/gtest.h"

#include "chrono_vehicle/tracked_vehicle/driveline/ChTrackDrivelineBDS.h"

using namespace chrono;
using namespace chrono::vehicle;

namespace {

class TestTrackDrivelineBDS : public ChTrackDrivelineBDS {
  public:
    TestTrackDrivelineBDS() : ChTrackDrivelineBDS("test_bds") {}

  protected:
    double GetDriveshaftInertia() const override { return 0.5; }
    double GetDifferentialBoxInertia() const override { return 0.6; }
    double GetConicalGearRatio() const override { return 0.2; }
    double GetDifferentialLockingLimit() const override { return 100.0; }
};

struct DrivelineCombineAccess : ChDrivelineTV {
    static void Combine(ChDrivelineTV& drv, const DriverInputs& inputs, double& left, double& right) {
        (drv.*(&DrivelineCombineAccess::CombineDriverInputs))(inputs, left, right);
    }
};

TEST(TrackDrivelineBDSInputs, CombinedBrakingAndSteeringClampedToUnitRange) {
    TestTrackDrivelineBDS drv;
    DriverInputs inputs{};
    double left = 0.0;
    double right = 0.0;

    // Full braking + full left steering must saturate at 1.0 instead of 2.0.
    inputs.m_braking = 1.0;
    inputs.m_steering = 1.0;
    DrivelineCombineAccess::Combine(drv, inputs, left, right);
    EXPECT_DOUBLE_EQ(left, 1.0);
    EXPECT_DOUBLE_EQ(right, 1.0);

    // Partial braking + right steering saturates the right track at 1.0.
    inputs.m_braking = 0.6;
    inputs.m_steering = -0.8;
    DrivelineCombineAccess::Combine(drv, inputs, left, right);
    EXPECT_DOUBLE_EQ(left, 0.6);
    EXPECT_DOUBLE_EQ(right, 1.0);

    // Non-saturating combination remains additive.
    inputs.m_braking = 0.25;
    inputs.m_steering = 0.5;
    DrivelineCombineAccess::Combine(drv, inputs, left, right);
    EXPECT_DOUBLE_EQ(left, 0.75);
    EXPECT_DOUBLE_EQ(right, 0.25);
}

}  // namespace
