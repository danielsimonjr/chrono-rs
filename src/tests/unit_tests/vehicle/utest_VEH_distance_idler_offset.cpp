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
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/tracked_vehicle/idler/ChDistanceIdler.h"
#include "chrono_vehicle/tracked_vehicle/test_rig/ChTrackTestRig.h"
#include "chrono_vehicle/tracked_vehicle/test_rig/ChTrackTestRigDataDriver.h"

using namespace chrono;
using namespace chrono::vehicle;

TEST(DistanceIdler, TensionerHasZeroDistanceOffsetAndInitialViolation) {
    SetChronoDataPath(CH_TRACK_DATA);
    SetVehicleDataPath(std::string(CH_TRACK_DATA) + "vehicle/");

    ChTrackTestRig rig(
        GetVehicleDataFile("M113_RS/track_assembly/M113_TrackAssemblySinglePin_Distance_Left.json"),
        false, ChContactMethod::NSC);
    rig.SetDriver(chrono_types::make_shared<ChTrackTestRigDataDriver>(
        GetVehicleDataFile("M113_RS/test_rig/TTR_inputs.dat")));
    rig.Initialize();

    auto idler = std::dynamic_pointer_cast<ChDistanceIdler>(rig.GetTrackAssembly()->GetIdler());
    ASSERT_NE(idler, nullptr);
    auto tensioner = idler->GetTensioner();
    ASSERT_NE(tensioner, nullptr);

    // ChLinkLockLinActuator defaults dist_offset to 0.1 m; ChDistanceIdler supplies full distance
    // via DistanceIdlerFunction and must set dist_offset = 0 so initial constraint violation is 0.
    EXPECT_DOUBLE_EQ(tensioner->GetDistanceOffset(), 0.0);

    tensioner->Update(0.0, UpdateFlags::UPDATE_ALL);
    const ChVectorDynamic<> C = tensioner->GetConstraintViolation();
    ASSERT_GE(C.size(), 1);
    EXPECT_NEAR(C(0), 0.0, 1e-12);
}
