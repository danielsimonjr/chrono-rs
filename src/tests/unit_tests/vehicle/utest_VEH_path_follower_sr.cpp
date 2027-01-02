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
#include <memory>
#include <string>
#include <vector>

#include "gtest/gtest.h"
#include "chrono/core/ChBezierCurve.h"
#include "chrono/core/ChDataPath.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/driver/ChPathFollowerDriver.h"
#include "chrono_vehicle/wheeled_vehicle/vehicle/WheeledVehicle.h"

using namespace chrono;
using namespace chrono::vehicle;

namespace {

std::shared_ptr<ChBezierCurve> MakeOpenPath() {
    std::vector<ChVector3d> pts = {
        ChVector3d(-20.0, 0.0, 0.5),
        ChVector3d(0.0, 0.0, 0.5),
        ChVector3d(20.0, 3.5, 0.5),
        ChVector3d(40.0, 3.5, 0.5),
    };
    return chrono_types::make_shared<ChBezierCurve>(pts);
}

ChFrameMoving<> MakePose(double x, double y, double yaw, double speed) {
    ChFrameMoving<> f;
    f.SetPos(ChVector3d(x, y, 1.0));
    f.SetRot(QuatFromAngleZ(yaw));
    f.SetPosDt(ChVector3d(speed * std::cos(yaw), speed * std::sin(yaw), 0.0));
    f.SetAngVelParent(VNULL);
    return f;
}

void PlaceChassis(ChWheeledVehicle& veh, const ChFrameMoving<>& f) {
    auto body = veh.GetChassisBody();
    body->SetFrameRefToAbs(ChFramed(f.GetPos(), f.GetRot()));
    body->SetPosDt(f.GetPosDt());
    body->SetAngVelParent(VNULL);
    body->Update(0.0, UpdateFlags::UPDATE_ALL);
}

class ReferenceDriverSR : public ChClosedLoopDriver {
  public:
    ReferenceDriverSR(ChVehicle& vehicle,
                      std::shared_ptr<ChBezierCurve> path,
                      double target_speed,
                      double max_wheel_turn_angle,
                      double axle_space)
        : ChClosedLoopDriver(vehicle, "ref", target_speed, 0.0, 0.0) {
        m_speed_controller = chrono_types::make_unique<ChSpeedControllerPID>();
        m_steering_controller =
            chrono_types::make_unique<ChPathSteeringControllerSR>(path, false, max_wheel_turn_angle, axle_space);
        Reset();
    }

    ReferenceDriverSR(ChVehicle& vehicle,
                      const std::string& steering_filename,
                      const std::string& speed_filename,
                      std::shared_ptr<ChBezierCurve> path,
                      double target_speed,
                      double max_wheel_turn_angle,
                      double axle_space)
        : ChClosedLoopDriver(vehicle, speed_filename, "ref", target_speed, 0.0, 0.0) {
        m_speed_controller = chrono_types::make_unique<ChSpeedControllerPID>(speed_filename);
        m_steering_controller = chrono_types::make_unique<ChPathSteeringControllerSR>(
            steering_filename, path, false, max_wheel_turn_angle, axle_space);
        Reset();
    }

    ChPathSteeringControllerSR& Steering() {
        return static_cast<ChPathSteeringControllerSR&>(*m_steering_controller);
    }
};

}  // namespace

TEST(PathFollowerDriverSR, DirectConstructorPreservesArguments) {
    SetChronoDataPath(CH_TRACK_DATA);
    SetVehicleDataPath(std::string(CH_TRACK_DATA) + "vehicle/");

    WheeledVehicle veh(GetVehicleDataFile("sedan/vehicle/Sedan_Vehicle.json"), ChContactMethod::SMC);
    veh.Initialize(ChCoordsys<>(ChVector3d(0, 0, 1.0), QUNIT));
    veh.GetChassisBody()->SetFixed(true);

    auto path = MakeOpenPath();
    const double max_wheel_turn_angle = 0.5;
    const double axle_space = 3.0;

    ChPathFollowerDriverSR driver(veh, path, "dlc", 8.0, max_wheel_turn_angle, axle_space, 0.0, 0.0);
    ReferenceDriverSR expected(veh, path, 8.0, max_wheel_turn_angle, axle_space);

    PlaceChassis(veh, MakePose(-15.0, 1.2, 0.1, 7.0));
    driver.Reset();
    expected.Reset();
    driver.GetSteeringController().SetGains(0.05, 2.0);
    expected.Steering().SetGains(0.05, 2.0);

    bool saw_nonzero = false;
    for (int k = 0; k < 8; ++k) {
        PlaceChassis(veh, MakePose(-15.0 + 2.5 * k, 1.2 - 0.1 * k, 0.1 - 0.02 * k, 7.0));
        driver.Advance(0.125);
        expected.Advance(0.125);
        if (std::abs(expected.GetSteering()) > 1e-4) {
            saw_nonzero = true;
        }
        EXPECT_NEAR(driver.GetSteering(), expected.GetSteering(), 1e-14) << "step " << k;
    }
    EXPECT_TRUE(saw_nonzero);
}

TEST(PathFollowerDriverSR, JsonConstructorPreservesArguments) {
    SetChronoDataPath(CH_TRACK_DATA);
    SetVehicleDataPath(std::string(CH_TRACK_DATA) + "vehicle/");

    WheeledVehicle veh(GetVehicleDataFile("sedan/vehicle/Sedan_Vehicle.json"), ChContactMethod::SMC);
    veh.Initialize(ChCoordsys<>(ChVector3d(0, 0, 1.0), QUNIT));
    veh.GetChassisBody()->SetFixed(true);

    auto path = MakeOpenPath();
    const std::string steering_json = GetVehicleDataFile("hmmwv/SteeringControllerSR.json");
    const std::string speed_json = GetVehicleDataFile("hmmwv/SpeedController.json");
    const double max_wheel_turn_angle = 0.5;
    const double axle_space = 3.0;

    ChPathFollowerDriverSR driver(veh, steering_json, speed_json, path, "dlc", 8.0, max_wheel_turn_angle, axle_space,
                                  0.0, 0.0);
    ReferenceDriverSR expected(veh, steering_json, speed_json, path, 8.0, max_wheel_turn_angle, axle_space);

    PlaceChassis(veh, MakePose(-15.0, 1.2, 0.1, 7.0));
    driver.Reset();
    expected.Reset();
    driver.GetSteeringController().SetGains(0.5, 5.0);
    expected.Steering().SetGains(0.5, 5.0);

    bool saw_nonzero = false;
    for (int k = 0; k < 8; ++k) {
        PlaceChassis(veh, MakePose(-15.0 + 2.5 * k, 1.2 - 0.1 * k, 0.1 - 0.02 * k, 7.0));
        driver.Advance(0.125);
        expected.Advance(0.125);
        if (std::abs(expected.GetSteering()) > 1e-4) {
            saw_nonzero = true;
        }
        EXPECT_NEAR(driver.GetSteering(), expected.GetSteering(), 1e-14) << "step " << k;
    }
    EXPECT_TRUE(saw_nonzero);
}
