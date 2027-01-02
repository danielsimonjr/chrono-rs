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

#include <vector>

#include "gtest/gtest.h"
#include "chrono/core/ChDataPath.h"
#include "chrono/physics/ChShaftsGearboxAngled.h"
#include "chrono/physics/ChSystem.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/wheeled_vehicle/driveline/ChShaftsDriveline6WD.h"
#include "chrono_vehicle/wheeled_vehicle/vehicle/WheeledVehicle.h"

using namespace chrono;
using namespace chrono::vehicle;

namespace {

class DistinctParamsDriveline6WD final : public ChShaftsDriveline6WD {
  public:
    DistinctParamsDriveline6WD() : ChShaftsDriveline6WD("DistinctParams6WD") {}

    double GetDriveshaftInertia() const override { return 0.11; }
    double GetCentralDifferentialBoxInertia() const override { return 0.22; }
    double GetToFrontDiffShaftInertia() const override { return 0.33; }
    double GetToRearDiffShaftInertia() const override { return 0.44; }
    double GetRearDifferentialBoxInertia() const override { return 3.75; }
    double GetFrontDifferentialBoxInertia() const override { return 1.25; }

    double GetRearConicalGearRatio() const override { return -0.35; }
    double GetFrontConicalGearRatio() const override { return -0.15; }

    double GetAxleDifferentialLockingLimit() const override { return 100.0; }
    double GetCentralDifferentialLockingLimit() const override { return 100.0; }
};

}  // namespace

TEST(ShaftsDriveline6WD, ShaftInertiasAndConicalGearRatiosMatchAxles) {
    SetChronoDataPath(CH_TRACK_DATA);
    SetVehicleDataPath(std::string(CH_TRACK_DATA) + "vehicle/");
    WheeledVehicle vehicle(GetVehicleDataFile("mtv/vehicle/MTV_Vehicle_WalkingBeam.json"), ChContactMethod::NSC);
    vehicle.Initialize(ChCoordsys<>(VNULL, QUNIT));

    auto* sys = vehicle.GetSystem();
    const size_t shafts_before = sys->GetShafts().size();
    const size_t items_before = sys->GetOtherPhysicsItems().size();

    DistinctParamsDriveline6WD driveline;
    driveline.Initialize(vehicle.GetChassis(), vehicle.GetAxles(), {0, 1, 2});

    // ChShaftsDriveline6WD::Initialize adds shafts in order:
    // driveshaft, front_shaft, rear1_shaft, rear2_shaft,
    // front_differentialbox, rear2_differentialbox, rear1_differentialbox.
    const auto& shafts = sys->GetShafts();
    ASSERT_EQ(shafts.size(), shafts_before + 7u);
    EXPECT_DOUBLE_EQ(shafts[shafts_before + 0]->GetInertia(), 0.11);
    EXPECT_DOUBLE_EQ(shafts[shafts_before + 1]->GetInertia(), 0.33);
    EXPECT_DOUBLE_EQ(shafts[shafts_before + 2]->GetInertia(), 0.44);
    EXPECT_DOUBLE_EQ(shafts[shafts_before + 3]->GetInertia(), 0.44);
    EXPECT_DOUBLE_EQ(shafts[shafts_before + 4]->GetInertia(), 1.25);
    EXPECT_DOUBLE_EQ(shafts[shafts_before + 5]->GetInertia(), 3.75);
    EXPECT_DOUBLE_EQ(shafts[shafts_before + 6]->GetInertia(), 3.75);

    // Conical gearboxes are added in order: front, rear2, rear1.
    std::vector<std::shared_ptr<ChShaftsGearboxAngled>> gears;
    const auto& items = sys->GetOtherPhysicsItems();
    for (size_t i = items_before; i < items.size(); ++i) {
        if (auto g = std::dynamic_pointer_cast<ChShaftsGearboxAngled>(items[i])) {
            gears.push_back(g);
        }
    }
    ASSERT_EQ(gears.size(), 3u);
    EXPECT_DOUBLE_EQ(gears[0]->GetTransmissionRatio(), 0.15);
    EXPECT_DOUBLE_EQ(gears[1]->GetTransmissionRatio(), 0.35);
    EXPECT_DOUBLE_EQ(gears[2]->GetTransmissionRatio(), 0.35);
}
