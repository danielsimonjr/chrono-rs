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

#include <string>

#include "gtest/gtest.h"
#include "chrono/core/ChDataPath.h"
#include "chrono/physics/ChMassProperties.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/chassis/RigidChassis.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/PushPipeAxle.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/ToeBarPushPipeAxle.h"

using namespace chrono;
using namespace chrono::vehicle;

namespace {

void CheckSuspensionInertiaMatchesBodies(const ChSystem& sys, const ChSuspension& susp) {
    const std::string prefix = susp.GetName() + "_";
    CompositeInertia composite;
    size_t body_count = 0;
    bool found_panhard = false;

    for (const auto& body : sys.GetBodies()) {
        if (body->GetName().rfind(prefix, 0) != 0)
            continue;
        ++body_count;
        if (body->GetName() == prefix + "panhardRod")
            found_panhard = true;
        composite.AddComponent(body->GetFrameCOMToAbs(), body->GetMass(), body->GetInertia());
    }

    ASSERT_TRUE(found_panhard);
    ASSERT_GT(body_count, 3u);

    const ChFrame<> xform = susp.GetTransform();
    const ChVector3d expected_com = xform.TransformPointParentToLocal(composite.GetCOM());
    const ChMatrix33<> expected_inertia = xform.GetRotMat().transpose() * composite.GetInertia() * xform.GetRotMat();

    EXPECT_NEAR(susp.GetMass(), composite.GetMass(), 1e-12);
    const ChVector3d got_com = susp.GetCOMFrame().GetPos();
    EXPECT_NEAR(got_com.x(), expected_com.x(), 1e-12);
    EXPECT_NEAR(got_com.y(), expected_com.y(), 1e-12);
    EXPECT_NEAR(got_com.z(), expected_com.z(), 1e-12);

    const ChMatrix33<> got_inertia = susp.GetInertia();
    for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 3; ++c) {
            EXPECT_NEAR(got_inertia(r, c), expected_inertia(r, c), 1e-11)
                << "inertia(" << r << "," << c << ") for " << susp.GetName();
        }
    }
}

}  // namespace

TEST(PushPipeAxle, MassAndInertiaIncludePanhardRodAndTubeInertia) {
    SetChronoDataPath(CH_TRACK_DATA);
    SetVehicleDataPath(std::string(CH_TRACK_DATA) + "vehicle/");

    ChSystemNSC sys;
    auto chassis = chrono_types::make_shared<RigidChassis>(GetVehicleDataFile("uaz/chassis/UAZBUS_Chassis.json"));
    chassis->Initialize(&sys, ChCoordsys<>(ChVector3d(1.0, -0.5, 0.4), QuatFromAngleZ(0.25)), 0.0);

    auto front = chrono_types::make_shared<ToeBarPushPipeAxle>(
        GetVehicleDataFile("uaz/suspension/UAZBUS_FrontPushPipeAxle.json"));
    front->Initialize(chassis, nullptr, nullptr, ChVector3d(1.15, 0.0, 0.0), 0.0, 0.0);
    front->UpdateInertiaProperties();

    auto rear =
        chrono_types::make_shared<PushPipeAxle>(GetVehicleDataFile("uaz/suspension/UAZBUS_RearPushPipeAxle.json"));
    rear->Initialize(chassis, nullptr, nullptr, ChVector3d(-1.15, 0.0, 0.0), 0.0, 0.0);
    rear->UpdateInertiaProperties();

    CheckSuspensionInertiaMatchesBodies(sys, *front);
    CheckSuspensionInertiaMatchesBodies(sys, *rear);
}
