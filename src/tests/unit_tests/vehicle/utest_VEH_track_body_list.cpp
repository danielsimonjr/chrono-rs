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

#include <algorithm>

#include "gtest/gtest.h"
#include "chrono/core/ChDataPath.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/tracked_vehicle/vehicle/TrackedVehicle.h"

using namespace chrono;
using namespace chrono::vehicle;

TEST(TrackAssembly, GetBodyListIncludesIdlerWheelAndRoadWheels) {
    SetChronoDataPath(CH_TRACK_DATA);
    SetVehicleDataPath(std::string(CH_TRACK_DATA) + "vehicle/");

    TrackedVehicle vehicle(GetVehicleDataFile("M113/vehicle/M113_Vehicle_SinglePin.json"), ChContactMethod::NSC);
    vehicle.Initialize(ChCoordsys<>(VNULL, QUNIT));

    const auto bodies = vehicle.GetBodyList();
    auto contains = [&](const std::shared_ptr<ChBody>& target) {
        return std::find(bodies.begin(), bodies.end(), target) != bodies.end();
    };

    for (VehicleSide side : {LEFT, RIGHT}) {
        auto assembly = vehicle.GetTrackAssembly(side);
        EXPECT_TRUE(contains(assembly->GetSprocket()->GetGearBody()));
        EXPECT_TRUE(contains(assembly->GetIdler()->GetCarrierBody()));
        EXPECT_TRUE(contains(assembly->GetIdler()->GetWheelBody()));

        ASSERT_GT(assembly->GetNumTrackSuspensions(), 0u);
        for (size_t i = 0; i < assembly->GetNumTrackSuspensions(); ++i) {
            EXPECT_TRUE(contains(assembly->GetTrackSuspension(i)->GetCarrierBody())) << "suspension arm " << i;
            EXPECT_TRUE(contains(assembly->GetTrackSuspension(i)->GetWheelBody())) << "road wheel " << i;
        }
    }

    EXPECT_EQ(bodies.size(), vehicle.GetSystem()->GetBodies().size());
}
