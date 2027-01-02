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

#include "chrono_models/vehicle/m113/M113_Vehicle.h"

using namespace chrono;
using namespace chrono::vehicle;

TEST(TrackAssemblyOutputTest, SetOutputTogglesAllTrackShoes) {
    m113::M113_Vehicle_SinglePin vehicle(true, DrivelineTypeTV::SIMPLE, BrakeType::SIMPLE, false, false, false,
                                         ChContactMethod::NSC, CollisionType::NONE);
    vehicle.Initialize(ChCoordsys<>());

    auto assembly = vehicle.GetTrackAssembly(LEFT);
    const size_t n_shoes = assembly->GetNumTrackShoes();
    ASSERT_GT(n_shoes, 1u);

    assembly->SetOutput(true);
    for (size_t i = 0; i < n_shoes; ++i) {
        EXPECT_TRUE(assembly->GetTrackShoe(i)->OutputEnabled()) << "shoe " << i << " after SetOutput(true)";
    }

    assembly->SetOutput(false);
    for (size_t i = 0; i < n_shoes; ++i) {
        EXPECT_FALSE(assembly->GetTrackShoe(i)->OutputEnabled()) << "shoe " << i << " after SetOutput(false)";
    }
}
