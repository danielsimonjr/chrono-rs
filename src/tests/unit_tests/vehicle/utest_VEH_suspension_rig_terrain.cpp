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
#include <cmath>

#include "gtest/gtest.h"
#include "chrono/core/ChDataPath.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/utils/ChVehicleUtilsJSON.h"
#include "chrono_vehicle/wheeled_vehicle/test_rig/ChSuspensionTestRig.h"
#include "chrono_vehicle/wheeled_vehicle/test_rig/ChSuspensionTestRigDriver.h"
#include "chrono_vehicle/wheeled_vehicle/vehicle/WheeledVehicle.h"

using namespace chrono;
using namespace chrono::vehicle;

namespace {

class ZeroRigDriver final : public ChSuspensionTestRigDriver {
  public:
    ZeroRigDriver() : ChSuspensionTestRigDriver() {}
};

class AsymmetricPostDriver final : public ChSuspensionTestRigDriver {
  public:
    AsymmetricPostDriver() : ChSuspensionTestRigDriver() {}

  protected:
    void Synchronize(double time) override {
        ChSuspensionTestRigDriver::Synchronize(time);
        for (int i = 0; i < m_naxles; ++i) {
            m_displLeft[i] = 0.8;
            m_displRight[i] = -0.8;
        }
    }
};

void AttachTMeasyTires(ChSuspensionTestRig& rig) {
    auto axle = rig.GetVehicle().GetAxle(0);
    for (auto& wheel : axle->GetWheels()) {
        auto tire = ReadTireJSON(GetVehicleDataFile("hmmwv/tire/HMMWV_TMeasyTire.json"));
        rig.GetVehicle().InitializeTire(tire, wheel, VisualizationType::NONE);
    }
}

}  // namespace

TEST(SuspensionTestRigTerrain, PushrodProducesNoPhantomGroundTireForce) {
    SetChronoDataPath(CH_TRACK_DATA);
    SetVehicleDataPath(std::string(CH_TRACK_DATA) + "vehicle/");

    auto vehicle = chrono_types::make_shared<WheeledVehicle>(
        GetVehicleDataFile("hmmwv/vehicle/HMMWV_Vehicle_4WD.json"), ChContactMethod::NSC);
    ChSuspensionTestRigPushrod rig(vehicle, {0}, 0.1);
    AttachTMeasyTires(rig);
    rig.SetDriver(chrono_types::make_shared<ZeroRigDriver>());
    rig.Initialize();
    rig.Advance(0.002);

    // Pushrod rig sets terrain height to -1000 m (no terrain under tires).
    // Before fixing TestRigTerrain::GetPoint, force-element tires hit a phantom plane at z = 0.
    const auto forceL = vehicle->GetTire(0, LEFT)->ReportTireForce(nullptr).force;
    const auto forceR = vehicle->GetTire(0, RIGHT)->ReportTireForce(nullptr).force;
    EXPECT_NEAR(forceL.Length(), 0.0, 1e-12);
    EXPECT_NEAR(forceR.Length(), 0.0, 1e-12);
}

TEST(SuspensionTestRigTerrain, PlatformTireForceTracksPostHeight) {
    SetChronoDataPath(CH_TRACK_DATA);
    SetVehicleDataPath(std::string(CH_TRACK_DATA) + "vehicle/");

    auto vehicle = chrono_types::make_shared<WheeledVehicle>(
        GetVehicleDataFile("hmmwv/vehicle/HMMWV_Vehicle_4WD.json"), ChContactMethod::NSC);
    ChSuspensionTestRigPlatform rig(vehicle, {0}, 0.1);
    AttachTMeasyTires(rig);
    rig.SetDriver(chrono_types::make_shared<AsymmetricPostDriver>());
    rig.Initialize();
    for (int i = 0; i < 20; ++i) {
        rig.Advance(0.002);
    }

    const double fzL = vehicle->GetTire(0, LEFT)->ReportTireForce(nullptr).force.z();
    const double fzR = vehicle->GetTire(0, RIGHT)->ReportTireForce(nullptr).force.z();
    // With opposite post displacements of +/-0.08 m, the tires contact the actual post heights
    // (realistic ~10-20 kN load with > 1 kN left/right asymmetry). Before fixing TestRigTerrain::GetPoint,
    // both tires hit the phantom z = 0 plane with > 300 kN load and nearly symmetric force.
    EXPECT_LT(std::max(fzL, fzR), 50000.0);
    EXPECT_GT(std::abs(fzL - fzR), 1000.0);
}
