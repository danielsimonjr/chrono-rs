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
// Regression test for issue #976: CityBus_SolidAxleFront and
// CityBus_SolidAxleRear must override ChSolidAxle::getTrackbarMass,
// getTrackbarRadius, and getTrackbarInertia so they are concrete and
// instantiable.
// =============================================================================

#include <cmath>
#include <type_traits>

#include "gtest/gtest.h"

#include "chrono/assets/ChVisualShapeCylinder.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono_models/vehicle/citybus/CityBus_Chassis.h"
#include "chrono_models/vehicle/citybus/CityBus_RotaryArm.h"
#include "chrono_models/vehicle/citybus/CityBus_SolidAxle.h"
#include "chrono_vehicle/wheeled_vehicle/ChWheeledVehicle.h"

using namespace chrono;
using namespace chrono::vehicle;
using namespace chrono::vehicle::citybus;

static_assert(!std::is_abstract<CityBus_SolidAxleFront>::value,
              "CityBus_SolidAxleFront must implement all ChSolidAxle pure virtuals");
static_assert(!std::is_abstract<CityBus_SolidAxleRear>::value,
              "CityBus_SolidAxleRear must implement all ChSolidAxle pure virtuals");

namespace {

class DummyCityBusVehicle : public ChWheeledVehicle {
  public:
    explicit DummyCityBusVehicle(ChSystem* sys) : ChWheeledVehicle("DummyCityBus", sys) {}
    unsigned int GetNumberAxles() const override { return 0; }
    double GetWheelbase() const override { return 7.184; }
    double GetMinTurningRadius() const override { return 12.0; }
    double GetMaxSteeringAngle() const override { return 0.5; }
};

void VerifySolidAxleInitializesAndSteps(std::shared_ptr<ChSolidAxle> susp,
                                        const ChVector3d& rel_loc,
                                        bool with_steering) {
    ChSystemNSC sys;
    sys.SetGravitationalAcceleration(ChVector3d(0, 0, -9.81));

    DummyCityBusVehicle veh(&sys);
    auto chassis = chrono_types::make_shared<CityBus_Chassis>("Chassis", true, CollisionType::NONE);
    chassis->Initialize(&veh, ChCoordsys<>(ChVector3d(0, 0, 1.0), QUNIT), 0.0, VehicleCollisionFamily::CHASSIS_FAMILY);

    std::shared_ptr<ChSteering> steering;
    if (with_steering) {
        steering = chrono_types::make_shared<CityBus_RotaryArm>("Steering");
        steering->Initialize(chassis, ChVector3d(0, 0, 0.545), QUNIT);
    }

    susp->Initialize(chassis, nullptr, steering, rel_loc, 0.0, 0.0);

    susp->AddVisualizationAssets(VisualizationType::PRIMITIVES);

    // Find the trackbar body created by ChSolidAxle::Construct and verify its
    // inertia and visualization assets are finite and non-degenerate.
    std::shared_ptr<ChBody> trackbar;
    for (const auto& body : sys.GetBodies()) {
        if (body->GetName() == susp->GetName() + "_trackBar") {
            trackbar = body;
            break;
        }
    }
    ASSERT_NE(trackbar, nullptr);
    EXPECT_GT(trackbar->GetMass(), 0.0);
    EXPECT_GT(trackbar->GetInertiaXX().x(), 0.0);
    EXPECT_GT(trackbar->GetInertiaXX().y(), 0.0);
    EXPECT_GT(trackbar->GetInertiaXX().z(), 0.0);
    const auto visual = trackbar->GetVisualModel();
    ASSERT_NE(visual, nullptr);
    ASSERT_EQ(visual->GetNumShapes(), 1u);
    const auto cylinder = std::dynamic_pointer_cast<ChVisualShapeCylinder>(visual->GetShape(0));
    ASSERT_NE(cylinder, nullptr);
    EXPECT_TRUE(std::isfinite(cylinder->GetHeight()));
    EXPECT_GT(cylinder->GetHeight(), 0.0);
    const auto& frame = visual->GetShapeFrame(0);
    EXPECT_TRUE(std::isfinite(frame.GetPos().Length()));
    EXPECT_TRUE(std::isfinite(frame.GetRot().Length()));

    EXPECT_GT(susp->GetTrack(), 1.5);

    for (int i = 0; i < 5; ++i) {
        sys.DoStepDynamics(1e-3);
    }

    EXPECT_TRUE(std::isfinite(susp->GetSpringLength(LEFT)));
    EXPECT_TRUE(std::isfinite(susp->GetSpringLength(RIGHT)));
    EXPECT_TRUE(std::isfinite(susp->GetShockLength(LEFT)));
    EXPECT_TRUE(std::isfinite(susp->GetShockLength(RIGHT)));
}

}  // namespace

TEST(CityBusSolidAxle, FrontIsConcreteAndInitializes) {
    auto front = chrono_types::make_shared<CityBus_SolidAxleFront>("FrontSusp");
    EXPECT_GT(front->getTrackbarMass(), 0.0);
    EXPECT_GT(front->getTrackbarRadius(), 0.0);
    EXPECT_GT(front->getTrackbarInertia().x(), 0.0);
    VerifySolidAxleInitializesAndSteps(front, ChVector3d(0, 0, 0.545), true);
}

TEST(CityBusSolidAxle, RearIsConcreteAndInitializes) {
    auto rear = chrono_types::make_shared<CityBus_SolidAxleRear>("RearSusp");
    EXPECT_GT(rear->getTrackbarMass(), 0.0);
    EXPECT_GT(rear->getTrackbarRadius(), 0.0);
    EXPECT_GT(rear->getTrackbarInertia().x(), 0.0);
    VerifySolidAxleInitializesAndSteps(rear, ChVector3d(-7.184, 0, 0.545), false);
}
