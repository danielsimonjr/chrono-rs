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
#include "chrono/core/ChDataPath.h"
#include "chrono/physics/ChSystem.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/wheeled_vehicle/driveline/ChShaftsDriveline4WD.h"
#include "chrono_vehicle/wheeled_vehicle/vehicle/WheeledVehicle.h"

using namespace chrono;
using namespace chrono::vehicle;

namespace {

class TestDriveline4WD final : public ChShaftsDriveline4WD {
  public:
    TestDriveline4WD() : ChShaftsDriveline4WD("Test4WD") {}

    double GetDriveshaftInertia() const override { return 0.5; }
    double GetCentralDifferentialBoxInertia() const override { return 0.6; }
    double GetToFrontDiffShaftInertia() const override { return 0.5; }
    double GetToRearDiffShaftInertia() const override { return 0.5; }
    double GetRearDifferentialBoxInertia() const override { return 0.6; }
    double GetFrontDifferentialBoxInertia() const override { return 0.6; }

    double GetRearConicalGearRatio() const override { return -0.2; }
    double GetFrontConicalGearRatio() const override { return -0.2; }

    double GetAxleDifferentialLockingLimit() const override { return 200.0; }
    double GetCentralDifferentialLockingLimit() const override { return 200.0; }
};

}  // namespace

TEST(ShaftsDriveline4WD, DisconnectDisablesCentralDifferentialAndClutch) {
    SetChronoDataPath(CH_TRACK_DATA);
    SetVehicleDataPath(std::string(CH_TRACK_DATA) + "vehicle/");
    WheeledVehicle vehicle(GetVehicleDataFile("hmmwv/vehicle/HMMWV_Vehicle_4WD.json"), ChContactMethod::NSC);
    vehicle.Initialize(ChCoordsys<>(VNULL, QUNIT));
    vehicle.GetChassis()->SetFixed(true);

    auto* sys = vehicle.GetSystem();
    const size_t before = sys->GetShafts().size();

    TestDriveline4WD driveline;
    driveline.Initialize(vehicle.GetChassis(), vehicle.GetAxles(), {0, 1});

    const auto& shafts = sys->GetShafts();
    ASSERT_EQ(shafts.size(), before + 5u);
    auto driveshaft = shafts[before + 0];
    auto front_shaft = shafts[before + 1];
    auto rear_shaft = shafts[before + 2];

    // Lock central differential clutch, then disconnect the driveline.
    driveline.LockCentralDifferential(0, true);
    driveline.Disconnect();

    // 1) Central differential must not transfer driveshaft torque to front/rear shafts.
    driveline.Synchronize(0.0, DriverInputs(), 100.0);
    sys->DoStepDynamics(0.01);
    EXPECT_GT(driveshaft->GetPosDt(), 1.0);
    EXPECT_NEAR(front_shaft->GetPosDt(), 0.0, 1e-12);
    EXPECT_NEAR(rear_shaft->GetPosDt(), 0.0, 1e-12);

    // 2) Central locking clutch must not couple front_shaft to rear_shaft when spinning.
    driveline.Synchronize(0.01, DriverInputs(), 0.0);
    front_shaft->SetPosDt(10.0);
    rear_shaft->SetPosDt(0.0);
    sys->DoStepDynamics(0.01);
    EXPECT_NEAR(rear_shaft->GetPosDt(), 0.0, 1e-12);
}
