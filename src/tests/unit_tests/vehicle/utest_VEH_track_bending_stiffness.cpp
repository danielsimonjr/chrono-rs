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

#include <memory>
#include <string>
#include <vector>

#include "gtest/gtest.h"
#include "chrono/core/ChDataPath.h"
#include "chrono/physics/ChLinkRSDA.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono_vehicle/ChVehicle.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/chassis/RigidChassis.h"
#include "chrono_vehicle/tracked_vehicle/track_assembly/TrackAssemblyDoublePin.h"
#include "chrono_vehicle/tracked_vehicle/track_assembly/TrackAssemblySinglePin.h"
#include "chrono_vehicle/tracked_vehicle/track_shoe/TrackShoeDoublePin.h"
#include "chrono_vehicle/utils/ChVehicleUtilsJSON.h"

using namespace chrono;
using namespace chrono::vehicle;

namespace {

class MinimalVehicle : public ChVehicle {
  public:
    explicit MinimalVehicle(ChSystem* sys) : ChVehicle("MinimalVehicle", sys) {}
    std::string GetTemplateName() const override { return "MinimalVehicle"; }
    void InitializeInertiaProperties() override {}
    void UpdateInertiaProperties() override {}
};

class TwoConnectorDoublePinAssembly : public TrackAssemblyDoublePin {
  public:
    TwoConnectorDoublePinAssembly(const rapidjson::Document& assembly_doc, const rapidjson::Document& shoe_doc)
        : TrackAssemblyDoublePin(assembly_doc) {
        m_bushing_data = chrono_types::make_shared<ChJoint::BushingData>();
        m_bushing_data->K_lin = 1e6;
        m_bushing_data->D_lin = 1e3;
        m_bushing_data->K_rot = 1e4;
        m_bushing_data->D_rot = 1e2;
        m_bushing_data->K_lin_dof = 1e6;
        m_bushing_data->D_lin_dof = 1e3;
        m_bushing_data->K_rot_dof = 0.0;
        m_bushing_data->D_rot_dof = 0.0;

        const size_t n = m_shoes.size();
        m_shoes.clear();
        for (size_t i = 0; i < n; ++i) {
            auto shoe = chrono_types::make_shared<TrackShoeDoublePin>(shoe_doc);
            shoe->SetName("shoe_" + std::to_string(i));
            m_shoes.push_back(shoe);
        }
    }
};

std::vector<std::shared_ptr<ChLinkRSDA>> CollectShoeRsdas(const ChSystem& sys) {
    std::vector<std::shared_ptr<ChLinkRSDA>> rsdas;
    for (const auto& link : sys.GetLinks()) {
        auto rsda = std::dynamic_pointer_cast<ChLinkRSDA>(link);
        if (rsda && rsda->GetName().find("_rsda") != std::string::npos) {
            rsdas.push_back(rsda);
        }
    }
    return rsdas;
}

void VerifyToggle(std::shared_ptr<ChTrackAssemblySegmented> assembly, size_t rsdas_per_shoe) {
    ChSystemSMC sys;
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    MinimalVehicle veh(&sys);
    auto chassis = chrono_types::make_shared<RigidChassis>(GetVehicleDataFile("M113/chassis/M113_Chassis.json"));
    chassis->Initialize(&veh, ChCoordsys<>(VNULL, QUNIT), 0.0);

    assembly->Initialize(chassis, ChVector3d(0.0, 1.0795, 0.0));

    auto rsdas = CollectShoeRsdas(sys);
    ASSERT_EQ(rsdas.size(), assembly->GetNumTrackShoes() * rsdas_per_shoe);

    // Initially enabled after Initialize.
    for (const auto& r : rsdas) {
        ASSERT_FALSE(r->IsDisabled());
    }

    // Disabling track bending stiffness must disable every pin RSDA.
    assembly->EnableTrackBendingStiffness(false);
    for (const auto& r : rsdas) {
        EXPECT_TRUE(r->IsDisabled()) << "RSDA " << r->GetName() << " remained enabled after Enable(false)";
    }

    // Re-enabling track bending stiffness must re-enable every pin RSDA.
    assembly->EnableTrackBendingStiffness(true);
    for (const auto& r : rsdas) {
        EXPECT_FALSE(r->IsDisabled()) << "RSDA " << r->GetName() << " was disabled after Enable(true)";
    }
}

}  // namespace

TEST(TrackBendingStiffness, SinglePinTogglesPinRsdas) {
    SetChronoDataPath(CH_TRACK_DATA);
    SetVehicleDataPath(std::string(CH_TRACK_DATA) + "vehicle/");

    rapidjson::Document d;
    ReadFileJSON(GetVehicleDataFile("M113/track_assembly/M113_TrackAssemblySinglePin_Left.json"), d);
    ASSERT_FALSE(d.IsNull());

    auto& alloc = d.GetAllocator();
    rapidjson::Value rsda(rapidjson::kObjectType);
    rsda.AddMember("Stiffness Rotational", 1000.0, alloc);
    rsda.AddMember("Damping Rotational", 10.0, alloc);
    d["Track Shoes"].AddMember("RSDA Data", rsda, alloc);

    auto assembly = chrono_types::make_shared<TrackAssemblySinglePin>(d);
    VerifyToggle(assembly, 1);
}

TEST(TrackBendingStiffness, DoublePinOneConnectorTogglesPinRsdas) {
    SetChronoDataPath(CH_TRACK_DATA);
    SetVehicleDataPath(std::string(CH_TRACK_DATA) + "vehicle/");

    auto assembly = chrono_types::make_shared<TrackAssemblyDoublePin>(
        GetVehicleDataFile("M113/track_assembly/M113_TrackAssemblyDoublePin_Left.json"));
    VerifyToggle(assembly, 2);
}

TEST(TrackBendingStiffness, DoublePinTwoConnectorsTogglesPinRsdas) {
    SetChronoDataPath(CH_TRACK_DATA);
    SetVehicleDataPath(std::string(CH_TRACK_DATA) + "vehicle/");

    rapidjson::Document asm_doc;
    ReadFileJSON(GetVehicleDataFile("M113/track_assembly/M113_TrackAssemblyDoublePin_Left.json"), asm_doc);
    ASSERT_FALSE(asm_doc.IsNull());

    rapidjson::Document shoe_doc;
    ReadFileJSON(GetVehicleDataFile("M113/track_shoe/M113_TrackShoeDoublePin.json"), shoe_doc);
    ASSERT_FALSE(shoe_doc.IsNull());
    shoe_doc["Topology"].SetString("Two Connectors", shoe_doc.GetAllocator());

    auto assembly = chrono_types::make_shared<TwoConnectorDoublePinAssembly>(asm_doc, shoe_doc);
    VerifyToggle(assembly, 4);
}
