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

#include "gtest/gtest.h"
#include "chrono/core/ChDataPath.h"
#include "chrono/physics/ChSystem.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/tracked_vehicle/vehicle/TrackedVehicle.h"

using namespace chrono;
using namespace chrono::vehicle;

TEST(DoublePin, JoinedConnectorInertia) {
    SetChronoDataPath(CH_TRACK_DATA);
    SetVehicleDataPath(std::string(CH_TRACK_DATA) + "vehicle/");
    TrackedVehicle vehicle(GetVehicleDataFile("M113/vehicle/M113_Vehicle_DoublePin.json"), ChContactMethod::SMC);
    vehicle.Initialize(ChCoordsys<>(VNULL, QUNIT));

    // Each physical connector has mass 2 kg and moments (0.1, 0.1, 0.1) kg m^2.
    // Their centres differ only along local Y by the 0.2781 m shoe width.
    const double shift = 2 * 2.0 * std::pow(0.2781 / 2, 2);
    size_t count = 0;
    for (const auto& body : vehicle.GetSystem()->GetBodies()) {
        if (body->GetName().find("_connector") == std::string::npos)
            continue;
        ++count;
        const auto inertia = body->GetInertiaXX();
        ASSERT_DOUBLE_EQ(body->GetMass(), 4.0);
        ASSERT_NEAR(inertia.x(), 0.2 + shift, 1e-14);
        ASSERT_NEAR(inertia.y(), 0.2, 1e-14);
        ASSERT_NEAR(inertia.z(), 0.2 + shift, 1e-14);
    }
    EXPECT_EQ(count, vehicle.GetNumTrackShoes(LEFT) + vehicle.GetNumTrackShoes(RIGHT));
    EXPECT_GT(count, 0u);
}

TEST(TrackedInertia, IndependentOfWorldFrame) {
    SetChronoDataPath(CH_TRACK_DATA);
    SetVehicleDataPath(std::string(CH_TRACK_DATA) + "vehicle/");
    const auto file = GetVehicleDataFile("M113/vehicle/M113_Vehicle_SinglePin.json");
    TrackedVehicle original(file, ChContactMethod::SMC);
    TrackedVehicle moved(file, ChContactMethod::SMC);
    original.Initialize(ChCoordsys<>(VNULL, QUNIT));
    moved.Initialize(ChCoordsys<>(ChVector3d(3, -5, 2), QuatFromAngleZ(CH_PI_2)));

    // Both the track and vehicle COM frames use axes parallel to their reference frame.
    // Translating and rotating the same assembly must leave all local moments unchanged.
    auto compare = [](const auto& a, const auto& b) {
        EXPECT_GT(a.GetMass(), 1.0);
        EXPECT_DOUBLE_EQ(a.GetMass(), b.GetMass());
        EXPECT_TRUE(b.GetCOMFrame().GetRotMat().isIdentity(1e-13));
        EXPECT_LT((b.GetCOMFrame().GetPos() - a.GetCOMFrame().GetPos()).Length(), 1e-10);
        EXPECT_GT(a.GetInertia().diagonal().minCoeff(), 0);
        EXPECT_GT(b.GetInertia().diagonal().minCoeff(), 0);
        EXPECT_LT((a.GetInertia() - b.GetInertia()).cwiseAbs().maxCoeff(), 1e-7);
    };
    for (auto side : {LEFT, RIGHT}) {
        SCOPED_TRACE(side);
        compare(*original.GetTrackAssembly(side), *moved.GetTrackAssembly(side));
    }
    compare(original, moved);
}
