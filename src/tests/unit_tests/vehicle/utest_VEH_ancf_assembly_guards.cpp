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
#include "chrono/physics/ChSystemSMC.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/tracked_vehicle/test_rig/ChTrackTestRig.h"
#include "chrono_vehicle/tracked_vehicle/test_rig/ChTrackTestRigDataDriver.h"
#include "chrono_vehicle/tracked_vehicle/track_assembly/TrackAssemblyBandANCF.h"
#include "chrono_vehicle/tracked_vehicle/vehicle/TrackedVehicle.h"

using namespace chrono;
using namespace chrono::vehicle;

TEST(TrackAssemblyBandANCF, InitializeWithoutShoesDoesNotCrash) {
    SetChronoDataPath(CH_TRACK_DATA);
    SetVehicleDataPath(std::string(CH_TRACK_DATA) + "vehicle/");

    ChTrackTestRig rig(
        GetVehicleDataFile("M113/track_assembly/M113_TrackAssemblyBandANCF_Left.json"),
        false, ChContactMethod::SMC);
    rig.SetDriver(chrono_types::make_shared<ChTrackTestRigDataDriver>(
        GetVehicleDataFile("M113/test_rig/TTR_inputs.dat")));
    rig.Initialize();

    EXPECT_EQ(rig.GetTrackAssembly()->GetNumTrackShoes(), 0u);
}

TEST(TrackAssemblyBandANCF, AssembleWithNullCollisionSystemDoesNotCrash) {
    SetChronoDataPath(CH_TRACK_DATA);
    SetVehicleDataPath(std::string(CH_TRACK_DATA) + "vehicle/");

    ChSystemSMC sys;
    ASSERT_EQ(sys.GetCollisionSystem(), nullptr);

    TrackedVehicle vehicle(&sys, GetVehicleDataFile("M113/vehicle/M113_Vehicle_BandANCF.json"));
    vehicle.Initialize(ChCoordsys<>(VNULL, QUNIT));

    EXPECT_GT(vehicle.GetTrackAssembly(LEFT)->GetNumTrackShoes(), 0u);
    EXPECT_GT(vehicle.GetTrackAssembly(RIGHT)->GetNumTrackShoes(), 0u);
}
