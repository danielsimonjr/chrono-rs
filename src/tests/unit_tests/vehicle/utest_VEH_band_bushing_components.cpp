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
#include <string>

#include "gtest/gtest.h"
#include "chrono/core/ChDataPath.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/tracked_vehicle/vehicle/TrackedVehicle.h"

using namespace chrono;
using namespace chrono::vehicle;

TEST(TrackShoeBandBushing, PopulateComponentListWhenOutputDisabled) {
    SetChronoDataPath(CH_TRACK_DATA);
    SetVehicleDataPath(std::string(CH_TRACK_DATA) + "vehicle/");

    // Default TrackedVehicle initializes track shoes with m_output == false.
    TrackedVehicle vehicle(GetVehicleDataFile("M113/vehicle/M113_Vehicle_BandBushing.json"), ChContactMethod::NSC);
    vehicle.Initialize(ChCoordsys<>(VNULL, QUNIT));

    auto assembly = vehicle.GetTrackAssembly(LEFT);
    ASSERT_GT(assembly->GetNumTrackShoes(), 0u);
    auto shoe0 = assembly->GetTrackShoe(0);
    ASSERT_FALSE(shoe0->OutputEnabled());

    // ChTrackedVehicle::GetBodyList() queries each shoe's populated component list.
    const auto bodies = vehicle.GetBodyList();
    EXPECT_NE(std::find(bodies.begin(), bodies.end(), shoe0->GetShoeBody()), bodies.end());

    // ExportComponentList() must also list the band shoe bodies and bushings.
    const std::string json = vehicle.ExportComponentList();
    EXPECT_NE(json.find(shoe0->GetShoeBody()->GetName()), std::string::npos);
}
