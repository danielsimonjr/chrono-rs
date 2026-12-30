// =============================================================================
// PROJECT CHRONO - http://projectchrono.org
//
// Use of this source code is governed by a BSD-style license that can be found
// in the LICENSE file at the top level of the distribution.
// =============================================================================

#include <gtest/gtest.h>

#include "chrono/assets/ChVisualModel.h"
#include "chrono/geometry/ChTriangleMeshConnected.h"
#include "chrono/input_output/ChUtilsJSON.h"
#include "chrono/physics/ChBody.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/tracked_vehicle/track_wheel/DoubleTrackWheel.h"
#include "chrono_vehicle/tracked_vehicle/track_wheel/SingleTrackWheel.h"

using namespace chrono;
using namespace chrono::vehicle;

namespace {

// Supply only the body used by the visualization path. No chassis or dynamics are needed.
template <class Wheel>
class VisualWheel : public Wheel {
  public:
    VisualWheel(const rapidjson::Document& d) : Wheel(d) { this->m_wheel = chrono_types::make_shared<ChBody>(); }
};

template <class Wheel>
void CheckWheel(const char* type, unsigned int cylinders) {
    rapidjson::Document d;
    d.Parse(R"({
        "Name":"Test wheel", "Type":"TrackWheel", "Template":"",
        "Wheel":{"Radius":0.255,"Width":0.181,"Gap":0.051,"Mass":25.76,"Inertia":[0.618,1.12,0.618]},
        "Contact Material":{"Coefficient of Friction":0.4,"Coefficient of Restitution":0.75},
        "Visualization":{"Mesh":"missing-idler.obj"}
    })");
    ASSERT_FALSE(d.HasParseError());
    d["Template"].SetString(type, d.GetAllocator());
    VisualWheel<Wheel> missing(d);
    missing.SetVisualizationType(VisualizationType::MESH);
    auto model = missing.GetBody()->GetVisualModel();
    ASSERT_TRUE(model);
    ASSERT_EQ(model->GetNumShapes(), cylinders);
    for (unsigned int i = 0; i < cylinders; ++i)
        EXPECT_EQ(model->GetShape(i)->GetType(), ChVisualShape::Type::CYLINDER);
    missing.SetVisualizationType(VisualizationType::NONE);
    EXPECT_EQ(model->GetNumShapes(), 0u);

    d["Visualization"]["Mesh"].SetString("models/cube.obj");
    VisualWheel<Wheel> valid(d);
    valid.SetVisualizationType(VisualizationType::MESH);
    model = valid.GetBody()->GetVisualModel();
    ASSERT_TRUE(model);
    ASSERT_EQ(model->GetNumShapes(), 1u);
    EXPECT_EQ(model->GetShape(0)->GetType(), ChVisualShape::Type::TRIANGLEMESH);
}

}  // namespace

TEST(TrackWheelVisuals, MissingOptionalMeshUsesPrimitives) {
    auto previous = GetVehicleDataPath();
    SetVehicleDataPath(CH_TRACK_DATA);
    CheckWheel<SingleTrackWheel>("SingleTrackWheel", 1);
    CheckWheel<DoubleTrackWheel>("DoubleTrackWheel", 2);
    SetVehicleDataPath(previous);
}

TEST(TrackedVehicleVisuals, M113BandMeshPaths) {
    const auto check = [](const char* part, const char* expected) {
        SCOPED_TRACE(part);
        rapidjson::Document d;
        ReadFileJSON(GetVehicleDataFile(part), d);
        ASSERT_TRUE(d.IsObject() && d.HasMember("Visualization"));
        const auto& visual = d["Visualization"];
        ASSERT_TRUE(visual.IsObject() && visual.HasMember("Mesh") && visual["Mesh"].IsString());
        const auto file = visual["Mesh"].GetString();
        EXPECT_STREQ(file, expected);
        auto mesh = ChTriangleMeshConnected::CreateFromWavefrontFile(GetVehicleDataFile(file), true, true);
        ASSERT_TRUE(mesh);
        EXPECT_GT(mesh->GetNumTriangles(), 0u);
    };
    const auto previous = GetVehicleDataPath();
    SetVehicleDataPath(CH_TRACK_DATA "vehicle/");
    check("M113/sprocket/M113_SprocketBand_Left.json", "M113/meshes/SprocketBand_L.obj");
    check("M113/sprocket/M113_SprocketBand_Right.json", "M113/meshes/SprocketBand_R.obj");
    check("M113/track_shoe/M113_TrackShoeBandANCF.json", "M113/meshes/TrackShoeBand.obj");
    check("M113/track_shoe/M113_TrackShoeBandBushing.json", "M113/meshes/TrackShoeBand.obj");
    SetVehicleDataPath(previous);
}
