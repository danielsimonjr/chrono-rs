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

#include "gtest/gtest.h"

#include "chrono/assets/ChVisualModel.h"
#include "chrono/assets/ChVisualShapeTriangleMesh.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_models/vehicle/marder/Marder_Vehicle.h"
#include "chrono_models/vehicle/m113/M113_Vehicle.h"

using namespace chrono;
using namespace chrono::vehicle;

TEST(TrackShoeMeshVisTest, MarderSinglePinLoadsMesh) {
    SetVehicleDataPath(CH_VEH_DATA);

    marder::Marder_Vehicle vehicle(true, TrackShoeType::SINGLE_PIN, DrivelineTypeTV::SIMPLE, BrakeType::SIMPLE,
                                   ChContactMethod::NSC, CollisionType::NONE);
    vehicle.Initialize(ChCoordsys<>());
    vehicle.SetTrackShoeVisualizationType(VisualizationType::MESH);

    auto shoe = vehicle.GetTrackShoe(LEFT, 0);
    ASSERT_NE(shoe->GetShoeBody()->GetVisualModel(), nullptr);
    ASSERT_GT(shoe->GetShoeBody()->GetVisualModel()->GetNumShapes(), 0u);
    auto shape = shoe->GetShoeBody()->GetVisualModel()->GetShape(0);
    auto mesh_shape = std::dynamic_pointer_cast<ChVisualShapeTriangleMesh>(shape);
    ASSERT_NE(mesh_shape, nullptr);
    EXPECT_GT(mesh_shape->GetMesh()->GetNumTriangles(), 0u);
}

TEST(TrackShoeMeshVisTest, M113DoublePinHandlesMeshVis) {
    SetVehicleDataPath(CH_VEH_DATA);

    m113::M113_Vehicle_DoublePin vehicle(true, DoublePinTrackShoeType::ONE_CONNECTOR, DrivelineTypeTV::SIMPLE,
                                         BrakeType::SIMPLE, false, false, false, ChContactMethod::NSC,
                                         CollisionType::NONE);
    vehicle.Initialize(ChCoordsys<>());
    vehicle.SetTrackShoeVisualizationType(VisualizationType::MESH);

    auto shoe = vehicle.GetTrackShoe(LEFT, 0);
    ASSERT_NE(shoe->GetShoeBody()->GetVisualModel(), nullptr);
    auto vis_model = shoe->GetShoeBody()->GetVisualModel();
    ASSERT_GT(vis_model->GetNumShapes(), 0u);
    for (unsigned int i = 0; i < vis_model->GetNumShapes(); ++i) {
        auto mesh_shape = std::dynamic_pointer_cast<ChVisualShapeTriangleMesh>(vis_model->GetShape(i));
        if (mesh_shape) {
            ASSERT_NE(mesh_shape->GetMesh(), nullptr);
            EXPECT_GT(mesh_shape->GetMesh()->GetNumTriangles(), 0u);
        }
    }
}
