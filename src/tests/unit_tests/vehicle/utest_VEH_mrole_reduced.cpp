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
//
// Regression test for mrole_Reduced::Initialize (2 axles) vs mrole_Full (4 axles).
// Ensures mrole::Initialize does not index past m_vehicle->GetAxles() for any
// supported tire type or CTIS mode.
//
// =============================================================================

#include <string>
#include <vector>

#include "gtest/gtest.h"

#include "chrono_models/vehicle/mrole/mrole.h"

using namespace chrono;
using namespace chrono::vehicle;
using namespace chrono::vehicle::mrole;

namespace {

void VerifyTiresInitialized(const ChWheeledVehicle& veh, unsigned int expected_axles) {
    ASSERT_EQ(veh.GetNumberAxles(), expected_axles);
    for (unsigned int i = 0; i < expected_axles; ++i) {
        auto axle = veh.GetAxle(i);
        ASSERT_NE(axle, nullptr);
        ASSERT_EQ(axle->GetWheels().size(), 2u);
        for (const auto& wheel : axle->GetWheels()) {
            ASSERT_NE(wheel, nullptr);
            EXPECT_NE(wheel->GetTire(), nullptr);
        }
    }
}

}  // namespace

TEST(MroleInitialize, ReducedRigidTires) {
    mrole_Reduced veh;
    veh.SetContactMethod(ChContactMethod::NSC);
    veh.SetChassisFixed(true);
    veh.SetTireType(TireModelType::RIGID);
    veh.Initialize();

    VerifyTiresInitialized(veh.GetVehicle(), 2);
}

TEST(MroleInitialize, ReducedTMeasyAllCTISModes) {
    for (int mode = 0; mode < 3; ++mode) {
        mrole_Reduced veh;
        veh.SetContactMethod(ChContactMethod::NSC);
        veh.SetChassisFixed(true);
        veh.SetTireType(TireModelType::TMEASY);
        if (mode == 0)
            veh.SelectRoadOperation();
        else if (mode == 1)
            veh.SelectOffroadSoilOperation();
        else
            veh.SelectOffroadSandOperation();

        veh.Initialize();
        VerifyTiresInitialized(veh.GetVehicle(), 2);
    }
}

TEST(MroleInitialize, FullControlPreservesFourAxlesAndNames) {
    mrole_Full veh;
    veh.SetContactMethod(ChContactMethod::NSC);
    veh.SetChassisFixed(true);
    veh.SetTireType(TireModelType::TMEASY);
    veh.Initialize();

    VerifyTiresInitialized(veh.GetVehicle(), 4);
    const std::vector<std::pair<std::string, std::string>> expected = {
        {"FL1", "FR1"}, {"FL2", "FR2"}, {"RL1", "RR1"}, {"RL2", "RR2"}};
    for (unsigned int i = 0; i < 4; ++i) {
        EXPECT_EQ(veh.GetVehicle().GetAxle(i)->m_wheels[LEFT]->GetTire()->GetName(), expected[i].first);
        EXPECT_EQ(veh.GetVehicle().GetAxle(i)->m_wheels[RIGHT]->GetTire()->GetName(), expected[i].second);
    }
}
