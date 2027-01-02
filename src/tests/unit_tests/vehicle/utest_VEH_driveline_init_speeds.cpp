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
#include "chrono/physics/ChShaftsGearboxAngled.h"
#include "chrono/physics/ChSystem.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/wheeled_vehicle/driveline/ChShaftsDriveline4WD.h"
#include "chrono_vehicle/wheeled_vehicle/driveline/ChShaftsDriveline6WD.h"
#include "chrono_vehicle/wheeled_vehicle/driveline/ChShaftsDriveline8WD.h"
#include "chrono_vehicle/wheeled_vehicle/vehicle/WheeledVehicle.h"

using namespace chrono;
using namespace chrono::vehicle;

namespace {

class Test4WD final : public ChShaftsDriveline4WD {
  public:
    Test4WD() : ChShaftsDriveline4WD("Test4WD") {}
    double GetDriveshaftInertia() const override { return 0.5; }
    double GetCentralDifferentialBoxInertia() const override { return 0.6; }
    double GetToFrontDiffShaftInertia() const override { return 0.5; }
    double GetToRearDiffShaftInertia() const override { return 0.5; }
    double GetRearDifferentialBoxInertia() const override { return 0.6; }
    double GetFrontDifferentialBoxInertia() const override { return 0.6; }
    double GetRearConicalGearRatio() const override { return -0.25; }
    double GetFrontConicalGearRatio() const override { return -0.25; }
    double GetAxleDifferentialLockingLimit() const override { return 100.0; }
    double GetCentralDifferentialLockingLimit() const override { return 100.0; }
};

class Test6WD final : public ChShaftsDriveline6WD {
  public:
    Test6WD() : ChShaftsDriveline6WD("Test6WD") {}
    double GetDriveshaftInertia() const override { return 0.5; }
    double GetCentralDifferentialBoxInertia() const override { return 0.6; }
    double GetToFrontDiffShaftInertia() const override { return 0.5; }
    double GetToRearDiffShaftInertia() const override { return 0.5; }
    double GetRearDifferentialBoxInertia() const override { return 0.6; }
    double GetFrontDifferentialBoxInertia() const override { return 0.6; }
    double GetRearConicalGearRatio() const override { return -0.25; }
    double GetFrontConicalGearRatio() const override { return -0.25; }
    double GetAxleDifferentialLockingLimit() const override { return 100.0; }
    double GetCentralDifferentialLockingLimit() const override { return 100.0; }
};

class Test8WD final : public ChShaftsDriveline8WD {
  public:
    Test8WD() : ChShaftsDriveline8WD("Test8WD") {}
    double GetDriveshaftInertia() const override { return 0.5; }
    double GetGroupDiffInputShaftInertia() const override { return 0.5; }
    double GetAxleDiffInputShaftInertia() const override { return 0.5; }
    double GetAxleDiffBoxInertia() const override { return 0.6; }
    double GetAxleDiffConicalGearRatio() const override { return -0.25; }
    double GetCentralDifferentialLockingLimit() const override { return 100.0; }
    double GetGroupDifferentialLockingLimit() const override { return 100.0; }
    double GetAxleDifferentialLockingLimit() const override { return 100.0; }
};

void CheckBevelGearsConsistent(const ChSystem& sys, size_t items_before, size_t expected_gears) {
    const auto& items = sys.GetOtherPhysicsItems();
    size_t count = 0;
    for (size_t i = items_before; i < items.size(); ++i) {
        if (auto g = std::dynamic_pointer_cast<ChShaftsGearboxAngled>(items[i])) {
            ++count;
            // ChShaftsGearboxAngled kinematic constraint (stationary chassis):
            //   t0 * omega_1 - omega_2 = 0
            const double omega1 = g->GetShaft1()->GetPosDt();
            const double omega2 = g->GetShaft2()->GetPosDt();
            const double t0 = g->GetTransmissionRatio();
            EXPECT_NEAR(t0 * omega1 - omega2, 0.0, 1e-12);
        }
    }
    EXPECT_EQ(count, expected_gears);
}

}  // namespace

TEST(ShaftsDrivelineInitSpeeds, ConicalGearInputSpeedsSatisfyConstraint) {
    SetChronoDataPath(CH_TRACK_DATA);
    SetVehicleDataPath(std::string(CH_TRACK_DATA) + "vehicle/");

    WheeledVehicle vehicle(GetVehicleDataFile("hmmwv/vehicle/HMMWV_Vehicle_4WD.json"), ChContactMethod::NSC);
    vehicle.Initialize(ChCoordsys<>(VNULL, QUNIT), 0.0);

    // Assign non-zero initial axle shaft angular speeds (stationary chassis).
    const auto& base_axles = vehicle.GetAxles();
    base_axles[0]->m_suspension->GetAxle(LEFT)->SetPosDt(8.0);
    base_axles[0]->m_suspension->GetAxle(RIGHT)->SetPosDt(8.0);
    base_axles[1]->m_suspension->GetAxle(LEFT)->SetPosDt(8.0);
    base_axles[1]->m_suspension->GetAxle(RIGHT)->SetPosDt(8.0);

    auto* sys = vehicle.GetSystem();

    // 4WD
    {
        const size_t before = sys->GetOtherPhysicsItems().size();
        Test4WD d4;
        d4.Initialize(vehicle.GetChassis(), base_axles, {0, 1});
        CheckBevelGearsConsistent(*sys, before, 2u);
        // t0 = -(-0.25) = +0.25, omega_box = 8.0 => omega_in = 8.0 / 0.25 = +32.0.
        EXPECT_NEAR(d4.GetOutputDriveshaftSpeed(), 32.0, 1e-12);
    }

    // 6WD
    {
        ChAxleList axles3 = {base_axles[0], base_axles[1], base_axles[1]};
        const size_t before = sys->GetOtherPhysicsItems().size();
        Test6WD d6;
        d6.Initialize(vehicle.GetChassis(), axles3, {0, 1, 2});
        CheckBevelGearsConsistent(*sys, before, 3u);
        EXPECT_NEAR(d6.GetOutputDriveshaftSpeed(), 32.0, 1e-12);
    }

    // 8WD
    {
        ChAxleList axles4 = {base_axles[0], base_axles[1], base_axles[0], base_axles[1]};
        const size_t before = sys->GetOtherPhysicsItems().size();
        Test8WD d8;
        d8.Initialize(vehicle.GetChassis(), axles4, {0, 1, 2, 3});
        CheckBevelGearsConsistent(*sys, before, 4u);
        EXPECT_NEAR(d8.GetOutputDriveshaftSpeed(), 32.0, 1e-12);
    }
}
