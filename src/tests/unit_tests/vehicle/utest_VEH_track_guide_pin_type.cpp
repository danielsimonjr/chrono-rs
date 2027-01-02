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

#include <cstring>
#include <new>

#include "gtest/gtest.h"
#include "chrono/core/ChDataPath.h"
#include "chrono/physics/ChContactMaterialNSC.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/tracked_vehicle/idler/TranslationalIdler.h"
#include "chrono_vehicle/tracked_vehicle/suspension/TranslationalDamperSuspension.h"
#include "chrono_vehicle/tracked_vehicle/track_wheel/ChSingleTrackWheel.h"
#include "chrono_vehicle/tracked_vehicle/vehicle/TrackedVehicle.h"

using namespace chrono;
using namespace chrono::vehicle;

namespace {

class LateralTrackWheel final : public ChSingleTrackWheel {
  public:
    LateralTrackWheel() : ChSingleTrackWheel("LateralWheel") {}

    double GetMass() const override { return 10.0; }
    const ChVector3d& GetInertia() override { return m_inertia; }
    double GetRadius() const override { return 0.25; }
    double GetWidth() const override { return 0.15; }

  protected:
    void CreateContactMaterial(ChContactMethod) override {
        m_material = chrono_types::make_shared<ChContactMaterialNSC>();
    }

  private:
    ChVector3d m_inertia{0.5, 1.0, 0.5};
};

class LateralIdler final : public TranslationalIdler {
  public:
    explicit LateralIdler(const std::string& filename) : TranslationalIdler(filename) {
        m_idler_wheel = chrono_types::make_shared<LateralTrackWheel>();
    }
};

class LateralSuspension final : public TranslationalDamperSuspension {
  public:
    explicit LateralSuspension(const std::string& filename) : TranslationalDamperSuspension(filename, true, false) {
        m_road_wheel = chrono_types::make_shared<LateralTrackWheel>();
    }
};

}  // namespace

TEST(TrackGuidePinType, ConstructorsInitializeType) {
    SetChronoDataPath(CH_TRACK_DATA);
    SetVehicleDataPath(std::string(CH_TRACK_DATA) + "vehicle/");

    alignas(TranslationalIdler) unsigned char idler_buf[sizeof(TranslationalIdler)];
    std::memset(idler_buf, 0x5a, sizeof(idler_buf));
    auto* idler =
        new (idler_buf) TranslationalIdler(GetVehicleDataFile("M113/idler/M113_DoubleIdler_Left.json"));
    EXPECT_EQ(idler->GetType(), GuidePinType::CENTRAL_PIN);
    idler->~TranslationalIdler();

    alignas(TranslationalDamperSuspension) unsigned char susp_buf[sizeof(TranslationalDamperSuspension)];
    std::memset(susp_buf, 0x5a, sizeof(susp_buf));
    auto* susp = new (susp_buf) TranslationalDamperSuspension(
        GetVehicleDataFile("M113/suspension/M113_TranslationalDamperSuspension_Left.json"), true, false);
    EXPECT_EQ(susp->GetType(), GuidePinType::CENTRAL_PIN);
    susp->~TranslationalDamperSuspension();
}

TEST(TrackGuidePinType, InitializeSetsTypeFromWheel) {
    SetChronoDataPath(CH_TRACK_DATA);
    SetVehicleDataPath(std::string(CH_TRACK_DATA) + "vehicle/");

    TrackedVehicle vehicle(GetVehicleDataFile("M113/vehicle/M113_Vehicle_SinglePin.json"), ChContactMethod::NSC);
    vehicle.Initialize(ChCoordsys<>(VNULL, QUNIT));

    auto assembly = vehicle.GetTrackAssembly(LEFT);
    EXPECT_EQ(assembly->GetIdler()->GetType(), GuidePinType::CENTRAL_PIN);
    for (size_t i = 0; i < assembly->GetNumTrackSuspensions(); ++i) {
        EXPECT_EQ(assembly->GetTrackSuspension(i)->GetType(), GuidePinType::CENTRAL_PIN);
    }

    LateralIdler lat_idler(GetVehicleDataFile("M113/idler/M113_DoubleIdler_Left.json"));
    lat_idler.Initialize(vehicle.GetChassis(), ChVector3d(-2.0, 1.0, 0.0), assembly.get());
    EXPECT_EQ(lat_idler.GetType(), GuidePinType::LATERAL_PIN);

    LateralSuspension lat_susp(GetVehicleDataFile("M113/suspension/M113_TranslationalDamperSuspension_Left.json"));
    lat_susp.Initialize(vehicle.GetChassis(), ChVector3d(0.0, 1.0, 0.0), assembly.get());
    EXPECT_EQ(lat_susp.GetType(), GuidePinType::LATERAL_PIN);
}
