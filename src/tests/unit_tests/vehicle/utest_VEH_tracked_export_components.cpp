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

#include <string>

#include "gtest/gtest.h"
#include "chrono/core/ChDataPath.h"
#include "chrono_thirdparty/rapidjson/document.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/chassis/RigidChassis.h"
#include "chrono_vehicle/tracked_vehicle/vehicle/TrackedVehicle.h"

using namespace chrono;
using namespace chrono::vehicle;

namespace {

class TrackedVehicleWithRear final : public TrackedVehicle {
  public:
    TrackedVehicleWithRear(const std::string& filename, ChContactMethod contact_method)
        : TrackedVehicle(filename, contact_method) {}

    void AddRearChassis(const std::string& rear_chassis_json) {
        auto rear = chrono_types::make_shared<RigidChassisRear>(rear_chassis_json);
        rear->Initialize(m_chassis, static_cast<int>(m_chassis_rear.size()));
        m_chassis_rear.push_back(rear);
    }
};

}  // namespace

TEST(TrackedVehicleExport, IncludesDrivelineAndRearChassis) {
    SetChronoDataPath(CH_TRACK_DATA);
    SetVehicleDataPath(std::string(CH_TRACK_DATA) + "vehicle/");

    TrackedVehicleWithRear vehicle(GetVehicleDataFile("M113/vehicle/M113_Vehicle_SinglePin.json"),
                                   ChContactMethod::NSC);
    vehicle.Initialize(ChCoordsys<>(VNULL, QUNIT));
    vehicle.AddRearChassis(GetVehicleDataFile("articulated_chassis/ACV_RearChassis.json"));

    const std::string json_str = vehicle.ExportComponentList();
    rapidjson::Document doc;
    doc.Parse(json_str.c_str());
    ASSERT_FALSE(doc.HasParseError());
    ASSERT_TRUE(doc.IsObject());

    ASSERT_TRUE(doc.HasMember("chassis"));
    ASSERT_TRUE(doc.HasMember("left track"));
    ASSERT_TRUE(doc.HasMember("right track"));

    ASSERT_TRUE(doc.HasMember("driveline"));
    ASSERT_TRUE(doc["driveline"].IsObject());
    EXPECT_STREQ(doc["driveline"]["name"].GetString(), vehicle.GetDriveline()->GetName().c_str());
    EXPECT_STREQ(doc["driveline"]["template"].GetString(), vehicle.GetDriveline()->GetTemplateName().c_str());

    ASSERT_TRUE(doc.HasMember("rear chassis"));
    ASSERT_TRUE(doc["rear chassis"].IsArray());
    ASSERT_EQ(doc["rear chassis"].Size(), 1u);
    EXPECT_STREQ(doc["rear chassis"][0]["name"].GetString(), vehicle.GetChassisRear(0)->GetName().c_str());
    EXPECT_STREQ(doc["rear chassis"][0]["template"].GetString(), vehicle.GetChassisRear(0)->GetTemplateName().c_str());
}
