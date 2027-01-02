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
#include <string>

#include "gtest/gtest.h"
#include "chrono/core/ChDataPath.h"
#include "chrono/physics/ChLinkRSDA.h"
#include "chrono_thirdparty/rapidjson/document.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/tracked_vehicle/vehicle/TrackedVehicle.h"

using namespace chrono;
using namespace chrono::vehicle;

TEST(ChPartExport, ExportRotSpringListProducesValidPositionAndAxis) {
    SetChronoDataPath(CH_TRACK_DATA);
    SetVehicleDataPath(std::string(CH_TRACK_DATA) + "vehicle/");

    // M113 suspensions use ChLinkRSDA torsion-bar springs exported via ChPart::ExportRotSpringList.
    TrackedVehicle vehicle(GetVehicleDataFile("M113/vehicle/M113_Vehicle_SinglePin.json"), ChContactMethod::NSC);
    vehicle.Initialize(ChCoordsys<>(ChVector3d(1.5, -0.75, 0.5), QuatFromAngleZ(0.3)));

    const std::string json_str = vehicle.ExportComponentList();
    rapidjson::Document doc;
    doc.Parse(json_str.c_str());
    ASSERT_FALSE(doc.HasParseError());
    ASSERT_TRUE(doc.IsObject());

    const auto& left_susp = doc["left track"]["suspensions"];
    ASSERT_TRUE(left_susp.IsArray());
    ASSERT_GT(left_susp.Size(), 0u);

    const auto& rsda_list = left_susp[0]["rotational spring-dampers"];
    ASSERT_TRUE(rsda_list.IsArray());
    ASSERT_GT(rsda_list.Size(), 0u);

    const auto& rsda = rsda_list[0];
    const std::string rsda_name = rsda["name"].GetString();
    ASSERT_TRUE(rsda["pos"].IsArray());
    ASSERT_EQ(rsda["pos"].Size(), 3u);
    ASSERT_TRUE(rsda["axis"].IsArray());
    ASSERT_EQ(rsda["axis"].Size(), 3u);

    std::shared_ptr<ChLinkRSDA> matching_spring;
    for (const auto& link : vehicle.GetSystem()->GetLinks()) {
        if (link->GetName() == rsda_name) {
            matching_spring = std::dynamic_pointer_cast<ChLinkRSDA>(link);
            break;
        }
    }
    ASSERT_NE(matching_spring, nullptr);

    const auto susp0 = vehicle.GetTrackAssembly(LEFT)->GetTrackSuspension(0);
    const ChFrame<> frame = matching_spring->GetVisualModelFrame();
    const ChVector3d expected_pos = susp0->GetTransform().TransformPointParentToLocal(frame.GetPos());
    const ChVector3d expected_axis = susp0->GetTransform().TransformDirectionParentToLocal(frame.GetRotMat().GetAxisZ());

    EXPECT_NEAR(rsda["pos"][0].GetDouble(), expected_pos.x(), 1e-12);
    EXPECT_NEAR(rsda["pos"][1].GetDouble(), expected_pos.y(), 1e-12);
    EXPECT_NEAR(rsda["pos"][2].GetDouble(), expected_pos.z(), 1e-12);
    EXPECT_NEAR(rsda["axis"][0].GetDouble(), expected_axis.x(), 1e-12);
    EXPECT_NEAR(rsda["axis"][1].GetDouble(), expected_axis.y(), 1e-12);
    EXPECT_NEAR(rsda["axis"][2].GetDouble(), expected_axis.z(), 1e-12);
}
