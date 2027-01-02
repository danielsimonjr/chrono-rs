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

#include <cmath>
#include <string>

#include "gtest/gtest.h"
#include "chrono/core/ChDataPath.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/tracked_vehicle/vehicle/TrackedVehicle.h"

using namespace chrono;
using namespace chrono::vehicle;

TEST(TrackDrivelineBDSDisconnect, ZeroesReportedTorqueAndStopsDriveTransmission) {
    SetChronoDataPath(CH_TRACK_DATA);
    SetVehicleDataPath(std::string(CH_TRACK_DATA) + "vehicle/");

    TrackedVehicle vehicle(GetVehicleDataFile("M113/vehicle/M113_Vehicle_SinglePin_BDS.json"), ChContactMethod::SMC);
    vehicle.Initialize(ChCoordsys<>(VNULL, QUNIT));
    vehicle.GetChassis()->SetFixed(true);
    // Converge the solver, so that its remainder does not change the shaft speed after the disconnect.
    auto solver = vehicle.GetSystem()->GetSolver()->AsIterative();
    ASSERT_NE(solver, nullptr);
    solver->SetMaxIterations(500);
    solver->SetTolerance(0);

    auto driveline = vehicle.GetDriveline();
    ASSERT_NE(driveline, nullptr);

    DriverInputs inputs{0.0, 1.0, 0.0, 0.0};
    const double step = 1e-3;
    for (int i = 0; i < 5; ++i) {
        driveline->Synchronize(i * step, inputs, 500.0);
        vehicle.GetSystem()->DoStepDynamics(step);
    }

    ASSERT_GT(std::abs(driveline->GetSprocketTorque(LEFT)), 10.0);
    ASSERT_GT(std::abs(driveline->GetSprocketTorque(RIGHT)), 10.0);

    // Disconnect the driveline and continue calling Synchronize with nonzero torque.
    driveline->Disconnect();
    EXPECT_DOUBLE_EQ(driveline->GetSprocketTorque(LEFT), 0.0);
    EXPECT_DOUBLE_EQ(driveline->GetSprocketTorque(RIGHT), 0.0);

    const double drive_speed_at_disconnect = driveline->GetOutputDriveshaftSpeed();
    for (int i = 5; i < 10; ++i) {
        driveline->Synchronize(i * step, inputs, 500.0);
        vehicle.GetSystem()->DoStepDynamics(step);
    }

    EXPECT_DOUBLE_EQ(driveline->GetSprocketTorque(LEFT), 0.0);
    EXPECT_DOUBLE_EQ(driveline->GetSprocketTorque(RIGHT), 0.0);
    // Driveshaft must not keep accelerating from Synchronize's driveshaft_torque after Disconnect.
    EXPECT_NEAR(driveline->GetOutputDriveshaftSpeed(), drive_speed_at_disconnect, 1e-9);
}

TEST(TrackDrivelineBDSDisconnect, DisablesLockedDifferentialClutch) {
    SetChronoDataPath(CH_TRACK_DATA);
    SetVehicleDataPath(std::string(CH_TRACK_DATA) + "vehicle/");

    TrackedVehicle vehicle(GetVehicleDataFile("M113/vehicle/M113_Vehicle_SinglePin_BDS.json"), ChContactMethod::SMC);
    vehicle.Initialize(ChCoordsys<>(VNULL, QUNIT));
    vehicle.GetChassis()->SetFixed(true);

    auto driveline = vehicle.GetDriveline();
    ASSERT_NE(driveline, nullptr);
    driveline->LockDifferential(true);
    driveline->Disconnect();

    // Spin only the left sprocket axle after disconnect; right sprocket must stay decoupled.
    auto left_axle = vehicle.GetTrackAssembly(LEFT)->GetSprocket()->GetAxle();
    auto right_axle = vehicle.GetTrackAssembly(RIGHT)->GetSprocket()->GetAxle();
    left_axle->SetPosDt(10.0);
    right_axle->SetPosDt(0.0);

    DriverInputs inputs{0.0, 0.0, 0.0, 0.0};
    for (int i = 0; i < 5; ++i) {
        driveline->Synchronize(i * 1e-3, inputs, 0.0);
        vehicle.GetSystem()->DoStepDynamics(1e-3);
    }

    EXPECT_NEAR(right_axle->GetPosDt(), 0.0, 1e-6);
}
