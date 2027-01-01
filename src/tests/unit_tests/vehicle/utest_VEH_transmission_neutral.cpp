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

#include "chrono/physics/ChSystemNSC.h"
#include "chrono_vehicle/ChPowertrainAssembly.h"
#include "chrono_models/vehicle/generic/Generic_Chassis.h"
#include "chrono_models/vehicle/generic/powertrain/Generic_EngineShafts.h"
#include "chrono_models/vehicle/generic/powertrain/Generic_AutomaticTransmissionShafts.h"
#include "chrono_models/vehicle/generic/powertrain/Generic_ManualTransmissionShafts.h"

using namespace chrono;
using namespace chrono::vehicle;

namespace {

class DummyVehicle : public ChVehicle {
  public:
    explicit DummyVehicle(ChSystem* sys) : ChVehicle("dummy", sys) {}
    virtual std::string GetTemplateName() const override { return "Dummy"; }
    virtual void Initialize(const ChCoordsys<>&, double = 0) override {}
    virtual void InitializeInertiaProperties() override {}
    virtual void UpdateInertiaProperties() override {}
};

}  // namespace

TEST(TransmissionNeutralTest, AutomaticShaftsDecouplesTurbineInNeutral) {
    ChSystemNSC sys;
    DummyVehicle veh(&sys);
    auto chassis = chrono_types::make_shared<generic::Generic_Chassis>("chassis", true);
    chassis->Initialize(&veh, ChCoordsys<>(), 0.0);

    auto engine = chrono_types::make_shared<generic::Generic_EngineShafts>("engine");
    auto trans = chrono_types::make_shared<generic::Generic_AutomaticTransmissionShafts>("trans");
    ChPowertrainAssembly powertrain(engine, trans);
    powertrain.Initialize(chassis);

    // Shift to neutral while driveshaft is held at zero speed.
    trans->SetDriveMode(ChAutomaticTransmission::DriveMode::NEUTRAL);
    ASSERT_EQ(trans->GetCurrentGear(), 0);

    DriverInputs inputs{};
    inputs.m_throttle = 0.8;
    const double dt = 1e-3;
    for (int i = 0; i < 200; ++i) {
        double t = i * dt;
        powertrain.Synchronize(t, inputs, 0.0);
        sys.DoStepDynamics(dt);
        powertrain.Advance(dt);
    }

    // In neutral, the turbine shaft must spin freely instead of being locked at ~0 by a 1e20 ratio,
    // and zero torque must be transmitted to the driveshaft.
    EXPECT_GT(trans->GetTorqueConverterOutputSpeed(), 10.0);
    EXPECT_DOUBLE_EQ(trans->GetOutputDriveshaftTorque(), 0.0);

    // Shifting back to 1st gear must re-engage the gearbox and transmit torque.
    trans->SetDriveMode(ChAutomaticTransmission::DriveMode::FORWARD);
    ASSERT_EQ(trans->GetCurrentGear(), 1);
    for (int i = 0; i < 20; ++i) {
        double t = 0.2 + i * dt;
        powertrain.Synchronize(t, inputs, 0.0);
        sys.DoStepDynamics(dt);
        powertrain.Advance(dt);
    }
    EXPECT_GT(std::abs(trans->GetOutputDriveshaftTorque()), 10.0);

    // A gearbox that was loaded before neutral must not return its old torque when it is engaged again.
    trans->SetDriveMode(ChAutomaticTransmission::DriveMode::NEUTRAL);
    sys.DoStepDynamics(dt);
    trans->SetDriveMode(ChAutomaticTransmission::DriveMode::FORWARD);
    ASSERT_EQ(trans->GetCurrentGear(), 1);
    EXPECT_DOUBLE_EQ(trans->GetOutputDriveshaftTorque(), 0.0);
    sys.DoStepDynamics(dt);
    EXPECT_GT(std::abs(trans->GetOutputDriveshaftTorque()), 0.0);

    // Shift back to neutral before destruction to ensure clean teardown when detached.
    trans->SetDriveMode(ChAutomaticTransmission::DriveMode::NEUTRAL);
}

TEST(TransmissionNeutralTest, ManualShaftsDecouplesInNeutral) {
    ChSystemNSC sys;
    DummyVehicle veh(&sys);
    auto chassis = chrono_types::make_shared<generic::Generic_Chassis>("chassis", true);
    chassis->Initialize(&veh, ChCoordsys<>(), 0.0);

    auto engine = chrono_types::make_shared<generic::Generic_EngineShafts>("engine");
    auto trans = chrono_types::make_shared<generic::Generic_ManualTransmissionShafts>("trans");
    ChPowertrainAssembly powertrain(engine, trans);
    powertrain.Initialize(chassis);

    // The reported torque is zero by definition in neutral, so check that the gearbox really leaves the system.
    const auto num_items = sys.GetOtherPhysicsItems().size();
    trans->SetGear(0);
    ASSERT_EQ(trans->GetCurrentGear(), 0);
    EXPECT_EQ(sys.GetOtherPhysicsItems().size(), num_items - 1);

    DriverInputs inputs{};
    inputs.m_throttle = 0.8;
    const double dt = 1e-3;
    for (int i = 0; i < 100; ++i) {
        double t = i * dt;
        powertrain.Synchronize(t, inputs, 5.0);
        sys.DoStepDynamics(dt);
        powertrain.Advance(dt);
    }

    EXPECT_DOUBLE_EQ(trans->GetOutputDriveshaftTorque(), 0.0);

    // Re-engage 1st gear with clutch engaged and verify torque transfer resumes.
    trans->SetGear(1);
    EXPECT_EQ(sys.GetOtherPhysicsItems().size(), num_items);
    for (int i = 0; i < 20; ++i) {
        double t = 0.1 + i * dt;
        powertrain.Synchronize(t, inputs, 0.0);
        sys.DoStepDynamics(dt);
        powertrain.Advance(dt);
    }
    EXPECT_GT(std::abs(trans->GetOutputDriveshaftTorque()), 10.0);

    // A gearbox that was loaded before neutral must not return its old torque when it is engaged again.
    trans->SetGear(0);
    sys.DoStepDynamics(dt);
    trans->SetGear(1);
    ASSERT_EQ(trans->GetCurrentGear(), 1);
    EXPECT_DOUBLE_EQ(trans->GetOutputDriveshaftTorque(), 0.0);
    sys.DoStepDynamics(dt);
    EXPECT_GT(std::abs(trans->GetOutputDriveshaftTorque()), 0.0);

    // Leave in neutral at teardown.
    trans->SetGear(0);
}
