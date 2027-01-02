// =============================================================================
// PROJECT CHRONO - http://projectchrono.org
//
// Copyright (c) 2026 projectchrono.org
// All rights reserved.
//
// Use of this source code is governed by a BSD-style license that can be found
// in the LICENSE file at the top level of the distribution and at
// http://projectchrono.org/license-chrono.txt.
// =============================================================================
//
// Regression test for ChEngineShafts, ChAutomaticTransmissionShafts, and
// ChManualTransmissionShafts populating non-null shafts/couples in
// ChPart::Initialize() after shaft creation (issue #994).
//
// =============================================================================

#include "gtest/gtest.h"

#include "chrono_vehicle/ChPowertrainAssembly.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/chassis/RigidChassis.h"
#include "chrono_vehicle/powertrain/AutomaticTransmissionShafts.h"
#include "chrono_vehicle/powertrain/EngineShafts.h"
#include "chrono_vehicle/powertrain/ManualTransmissionShafts.h"
#include "chrono_vehicle/wheeled_vehicle/ChWheeledVehicle.h"

using namespace chrono;
using namespace chrono::vehicle;

namespace {

class MinimalVehicle : public ChWheeledVehicle {
  public:
    MinimalVehicle() : ChWheeledVehicle("minimal_veh", ChContactMethod::NSC) {
        m_chassis = chrono_types::make_shared<RigidChassis>(GetVehicleDataFile("hmmwv/chassis/HMMWV_Chassis.json"));
        m_chassis->Initialize(this, ChCoordsys<>(VNULL, QUNIT), 0.0);
    }

    std::string GetTemplateName() const override { return "MinimalVehicle"; }
    unsigned int GetNumberAxles() const override { return 0; }
    double GetWheelbase() const override { return 2.5; }
};

struct PartAccess : ChPart {
    static const auto& Get(const ChPart& part) { return (part.*(&PartAccess::GetComponents))(); }
};

void VerifyNonNullAndExport(const ChPart& part, size_t expected_shafts, size_t expected_couples) {
    const auto& comp = PartAccess::Get(part);
    ASSERT_EQ(comp.shafts.size(), expected_shafts);
    for (const auto& s : comp.shafts) {
        ASSERT_NE(s, nullptr);
    }
    ASSERT_EQ(comp.couples.size(), expected_couples);
    for (const auto& c : comp.couples) {
        ASSERT_NE(c, nullptr);
    }

    rapidjson::Document doc;
    doc.SetObject();
    part.ExportComponentList(doc);
    ASSERT_TRUE(doc.HasMember("shafts"));
    EXPECT_EQ(doc["shafts"].Size(), expected_shafts);
    ASSERT_TRUE(doc.HasMember("couples"));
    EXPECT_EQ(doc["couples"].Size(), expected_couples);
}

TEST(PowertrainComponentList, EngineAndAutomaticTransmissionShafts) {
    MinimalVehicle veh;
    auto engine = chrono_types::make_shared<EngineShafts>(GetVehicleDataFile("hmmwv/powertrain/HMMWV_EngineShafts.json"));
    auto trans = chrono_types::make_shared<AutomaticTransmissionShafts>(
        GetVehicleDataFile("hmmwv/powertrain/HMMWV_AutomaticTransmissionShafts.json"));
    auto powertrain = chrono_types::make_shared<ChPowertrainAssembly>(engine, trans);
    powertrain->Initialize(veh.GetChassis());

    EXPECT_EQ(trans->GetCurrentGear(), 1);
    VerifyNonNullAndExport(*engine, 2u, 2u);
    VerifyNonNullAndExport(*trans, 4u, 0u);
}

TEST(PowertrainComponentList, ManualTransmissionShafts) {
    MinimalVehicle veh;
    auto engine = chrono_types::make_shared<EngineShafts>(GetVehicleDataFile("hmmwv/powertrain/HMMWV_EngineShafts.json"));
    auto trans = chrono_types::make_shared<ManualTransmissionShafts>(
        GetVehicleDataFile("audi/json/audi_ManualTransmissionShafts.json"));
    auto powertrain = chrono_types::make_shared<ChPowertrainAssembly>(engine, trans);
    powertrain->Initialize(veh.GetChassis());

    EXPECT_EQ(trans->GetCurrentGear(), 1);
    VerifyNonNullAndExport(*trans, 4u, 1u);
}

}  // namespace
