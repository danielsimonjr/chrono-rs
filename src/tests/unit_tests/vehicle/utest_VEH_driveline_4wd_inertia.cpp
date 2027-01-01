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

class DistinctInertiaDriveline4WD final : public ChShaftsDriveline4WD {
  public:
    DistinctInertiaDriveline4WD() : ChShaftsDriveline4WD("DistinctInertia4WD") {}

    double GetDriveshaftInertia() const override { return 0.11; }
    double GetCentralDifferentialBoxInertia() const override { return 0.22; }
    double GetToFrontDiffShaftInertia() const override { return 0.33; }
    double GetToRearDiffShaftInertia() const override { return 0.44; }
    double GetRearDifferentialBoxInertia() const override { return 3.75; }
    double GetFrontDifferentialBoxInertia() const override { return 1.25; }

    double GetRearConicalGearRatio() const override { return -0.2; }
    double GetFrontConicalGearRatio() const override { return -0.2; }

    double GetAxleDifferentialLockingLimit() const override { return 100.0; }
    double GetCentralDifferentialLockingLimit() const override { return 100.0; }
};

}  // namespace

TEST(ShaftsDriveline4WD, FrontDifferentialBoxUsesFrontInertia) {
    SetChronoDataPath(CH_TRACK_DATA);
    SetVehicleDataPath(std::string(CH_TRACK_DATA) + "vehicle/");
    WheeledVehicle vehicle(GetVehicleDataFile("hmmwv/vehicle/HMMWV_Vehicle_4WD.json"), ChContactMethod::NSC);
    vehicle.Initialize(ChCoordsys<>(VNULL, QUNIT));

    auto* sys = vehicle.GetSystem();
    const size_t before = sys->GetShafts().size();

    DistinctInertiaDriveline4WD driveline;
    driveline.Initialize(vehicle.GetChassis(), vehicle.GetAxles(), {0, 1});

    const auto& shafts = sys->GetShafts();
    ASSERT_EQ(shafts.size(), before + 5u);

    // ChShaftsDriveline4WD::Initialize adds shafts in order:
    // driveshaft, front_shaft, rear_shaft, rear_differentialbox, front_differentialbox.
    EXPECT_DOUBLE_EQ(shafts[before + 0]->GetInertia(), 0.11);
    EXPECT_DOUBLE_EQ(shafts[before + 1]->GetInertia(), 0.33);
    EXPECT_DOUBLE_EQ(shafts[before + 2]->GetInertia(), 0.44);
    EXPECT_DOUBLE_EQ(shafts[before + 3]->GetInertia(), 3.75);
    EXPECT_DOUBLE_EQ(shafts[before + 4]->GetInertia(), 1.25);
}
