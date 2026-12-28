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
#include "chrono/assets/ChVisualShapeCylinder.h"
#include "chrono/core/ChDataPath.h"
#include "chrono/functions/ChFunctionConst.h"
#include "chrono/functions/ChFunctionSine.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/utils/ChVehicleUtilsJSON.h"
#include "chrono_vehicle/wheeled_vehicle/test_rig/ChWheelTestRig.h"

#ifndef CH_WHEEL_RACK_DATA
    #define CH_WHEEL_RACK_DATA "data/"
#endif

using namespace chrono;
using namespace chrono::vehicle;

namespace {

void CheckCylinder(const std::shared_ptr<ChBody>& rack) {
    auto visual = rack->GetVisualModel();
    ASSERT_TRUE(visual);
    ASSERT_EQ(visual->GetShapeInstances().size(), 1u);
    auto shape = std::dynamic_pointer_cast<ChVisualShapeCylinder>(visual->GetShape(0));
    ASSERT_TRUE(shape);

    const auto& local = visual->GetShapeFrame(0);
    EXPECT_NEAR(local.GetPos().Length(), 0, 1e-12);
    EXPECT_NEAR((local.GetRot().Rotate(VECT_Z) - VECT_Y).Length(), 0, 1e-12);
    const auto center = rack->GetVisualModelFrame() * local.GetPos();
    EXPECT_NEAR((center - rack->GetPos()).Length(), 0, 1e-12);
    EXPECT_DOUBLE_EQ(shape->GetRadius(), 0.025);
    EXPECT_DOUBLE_EQ(shape->GetHeight(), 0.4);
    ASSERT_FALSE(shape->GetMaterials().empty());
    auto material = shape->GetMaterial(0);
    ASSERT_TRUE(material);
    EXPECT_FLOAT_EQ(material->GetDiffuseColor().R, 0.35f);
    EXPECT_FLOAT_EQ(material->GetDiffuseColor().G, 0.32f);
    EXPECT_FLOAT_EQ(material->GetDiffuseColor().B, 0.29f);
    EXPECT_FLOAT_EQ(material->GetRoughness(), 0.6f);
}

class WheelRack : public ::testing::Test {
  protected:
    void SetUp() override {
        SetChronoDataPath(CH_WHEEL_RACK_DATA);
        SetVehicleDataPath(CH_WHEEL_RACK_DATA "vehicle/");
        sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
        sys.SetSolver(chrono_types::make_shared<ChSolverSparseQR>());
        wheel = ReadWheelJSON(GetVehicleDataFile("hmmwv/wheel/HMMWV_Wheel.json"));
        tire = ReadTireJSON(GetVehicleDataFile("hmmwv/tire/HMMWV_TMeasyTire.json"));
        ASSERT_TRUE(wheel);
        ASSERT_TRUE(tire);
    }

    void Configure(ChWheelTestRig& rig) {
        rig.SetVisualizationType(VisualizationType::NONE);
        rig.SetStepsize(1e-3);
        ChWheelTestRig::TerrainParamsRigid road;
        road.mu = 0.7f;
        rig.SetTerrainRigid(ChWheelTestRig::TerrainPatchSize(6, 4), road);
    }

    ChSystemSMC sys;
    std::shared_ptr<ChWheel> wheel;
    std::shared_ptr<ChTire> tire;
};

TEST_F(WheelRack, Steerable) {
    auto suspension = ReadSuspensionJSON(GetVehicleDataFile("hmmwv/suspension/HMMWV_DoubleWishboneFront.json"));
    ASSERT_TRUE(suspension);
    ChWheelTestRig rig(sys, wheel, tire, suspension);
    Configure(rig);
    rig.SetNormalLoad(9000);
    rig.SetLongSpeedFunction(chrono_types::make_shared<ChFunctionConst>(2.));
    rig.SetAngSpeedFunction(chrono_types::make_shared<ChFunctionConst>(4.4));
    rig.SetSteeringAngleFunction(chrono_types::make_shared<ChFunctionSine>(0.15, 2.));
    rig.EnableSteeringFeedback(true, 0.05);
    rig.Initialize(ChWheelTestRig::Mode::TEST, 0.5);
    auto rack = sys.SearchBody("rig_rack");
    ASSERT_TRUE(rack);
    CheckCylinder(rack);

    // Case 3, step 50 of rust/tests/wheel-rig-model.csv. The steering input is active after the drop.
    for (int i = 0; i < 50; ++i)
        rig.Advance(0.002);
    CheckCylinder(rack);
    EXPECT_NEAR(rig.GetSteeringActuatorCoordinate(), -0.003595716028406693, 1e-7);
    EXPECT_NEAR(rig.GetSteeringAngle(), 0.026495999903620084, 1e-7);
    auto force = rig.ReportWheelForce().force;
    EXPECT_NEAR(force.x(), 2919.942778052883, 0.1);
    EXPECT_NEAR(force.y(), -91.58830636488477, 0.1);
    EXPECT_NEAR(force.z(), 10315.622517742404, 0.1);
    for (const auto& channel : rig.GetOutputChannels()) {
        if (channel.name == "suspension_travel") {
            EXPECT_NEAR(channel.value, -0.075050618967114735, 1e-7);
            return;
        }
    }
    FAIL() << "No suspension travel channel";
}

TEST_F(WheelRack, BareWheel) {
    ChWheelTestRig rig(sys, wheel, tire);
    Configure(rig);
    rig.Initialize(ChWheelTestRig::Mode::SUSPEND, 0.5);
    EXPECT_FALSE(sys.SearchBody("rig_rack"));
}

TEST_F(WheelRack, NonSteerable) {
    auto suspension = ReadSuspensionJSON(GetVehicleDataFile("hmmwv/suspension/HMMWV_ThreeLinkIRS.json"));
    ASSERT_TRUE(suspension);
    ChWheelTestRig rig(sys, wheel, tire, suspension);
    Configure(rig);
    rig.SetNormalLoad(9000);
    rig.Initialize(ChWheelTestRig::Mode::SUSPEND, 0.5);
    EXPECT_FALSE(sys.SearchBody("rig_rack"));
}

}  // namespace
