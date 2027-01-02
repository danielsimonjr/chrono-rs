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

#include "chrono/physics/ChBodyEasy.h"
#include "chrono/physics/ChContactMaterialNSC.h"
#include "chrono/physics/ChSystemNSC.h"

using namespace chrono;

namespace {

double ReboundVelocityAfterImpact(double init_speed, double restitution, double min_bounce_speed) {
    ChSystemNSC sys;
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    sys.SetGravitationalAcceleration(VNULL);
    sys.SetMinBounceSpeed(min_bounce_speed);

    auto mat = chrono_types::make_shared<ChContactMaterialNSC>();
    mat->SetRestitution(static_cast<float>(restitution));
    mat->SetFriction(0.0f);

    // Fixed ground plane at z = 0 (top surface at z = 0).
    auto ground = chrono_types::make_shared<ChBodyEasyBox>(10.0, 10.0, 1.0, 1000.0, false, true, mat);
    ground->SetPos(ChVector3d(0, 0, -0.5));
    ground->SetFixed(true);
    sys.AddBody(ground);

    // Sphere of radius 0.1 touching the ground at z = 0.1 (zero initial penetration so settling yields v_z = 0).
    auto ball = chrono_types::make_shared<ChBodyEasySphere>(0.1, 1000.0, false, true, mat);
    ball->SetPos(ChVector3d(0, 0, 0.1));
    ball->SetPosDt(ChVector3d(0, 0, -init_speed));
    sys.AddBody(ball);

    sys.DoStepDynamics(1e-3);
    return ball->GetPosDt().z();
}

}  // namespace

TEST(NSCBounceThresholdTest, ComparesReboundSpeedAgainstMinBounceSpeed) {
    // Colliding speed |v_n| = 0.5 m/s > min_bounce_speed = 0.15 m/s,
    // but rebound speed e * |v_n| = 0.2 * 0.5 = 0.10 m/s < 0.15 m/s => settles with zero rebound.
    const double v_below = ReboundVelocityAfterImpact(0.5, 0.2, 0.15);
    EXPECT_NEAR(v_below, 0.0, 1e-4);

    // Same colliding speed |v_n| = 0.5 m/s with e = 0.8 => rebound speed e * |v_n| = 0.40 m/s > 0.15 m/s => rebounds.
    const double v_above = ReboundVelocityAfterImpact(0.5, 0.8, 0.15);
    EXPECT_NEAR(v_above, 0.40, 1e-3);

    // Lowering min_bounce_speed below e * |v_n| = 0.10 m/s enables the elastic bounce for the e = 0.2 impact.
    const double v_enabled = ReboundVelocityAfterImpact(0.5, 0.2, 0.05);
    EXPECT_NEAR(v_enabled, 0.10, 1e-3);
}
