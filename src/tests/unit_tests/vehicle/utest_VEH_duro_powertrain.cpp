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
// Regression test ensuring default-constructed Duro vehicles initialize with
// the implemented SHAFTS / AUTOMATIC_SHAFTS powertrain assembly rather than
// leaving GetPowertrainAssembly() null.
//
// =============================================================================

#include "gtest/gtest.h"

#include "chrono/physics/ChSystemNSC.h"
#include "chrono_models/vehicle/duro/Duro.h"
#include "chrono_vehicle/terrain/FlatTerrain.h"

using namespace chrono;
using namespace chrono::vehicle;
using namespace chrono::vehicle::duro;

TEST(DuroDefaultPowertrain, DefaultConstructorInitializesPowertrain) {
    Duro veh;
    veh.SetChassisFixed(true);
    veh.Initialize();

    auto pt = veh.GetVehicle().GetPowertrainAssembly();
    ASSERT_NE(pt, nullptr);
    ASSERT_NE(pt->GetEngine(), nullptr);
    ASSERT_NE(pt->GetTransmission(), nullptr);

    FlatTerrain terrain(0.0);
    DriverInputs inputs{0.0, 0.5, 0.0};
    for (int i = 0; i < 10; ++i) {
        double t = i * 0.002;
        veh.Synchronize(t, inputs, terrain);
        veh.Advance(0.002);
    }
    EXPECT_GT(pt->GetEngine()->GetMotorSpeed(), 0.0);
}

TEST(DuroDefaultPowertrain, SystemConstructorInitializesPowertrain) {
    ChSystemNSC sys;
    Duro veh(&sys);
    veh.SetChassisFixed(true);
    veh.Initialize();

    auto pt = veh.GetVehicle().GetPowertrainAssembly();
    ASSERT_NE(pt, nullptr);
    EXPECT_NE(pt->GetEngine(), nullptr);
    EXPECT_NE(pt->GetTransmission(), nullptr);
}
