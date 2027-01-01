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
#include "chrono/physics/ChBody.h"
#include "chrono/utils/ChBodyGeometry.h"

using namespace chrono;
using namespace chrono::utils;

TEST(ChBodyGeometry, CollisionVisualizationIncludesConvexHulls) {
    ChBodyGeometry geom;
    ChBodyGeometry::ConvexHullsShape group;
    group.matID = 0;
    group.is_mutable = true;
    // Two tetrahedron convex hulls in one group.
    group.hulls.push_back({
        ChVector3d(0, 0, 0),
        ChVector3d(1, 0, 0),
        ChVector3d(0, 1, 0),
        ChVector3d(0, 0, 1),
    });
    group.hulls.push_back({
        ChVector3d(2, 0, 0),
        ChVector3d(3, 0, 0),
        ChVector3d(2, 1, 0),
        ChVector3d(2, 0, 1),
    });
    geom.coll_hulls.push_back(group);

    auto body = chrono_types::make_shared<ChBody>();
    const ChFramed offset(ChVector3d(0.5, -0.25, 0.75), QuatFromAngleZ(0.4));
    geom.CreateVisualizationAssets(body, offset, VisualizationType::COLLISION, true);

    ASSERT_NE(body->GetVisualModel(), nullptr);
    const auto& instances = body->GetVisualModel()->GetShapeInstances();
    ASSERT_EQ(instances.size(), 2u);

    for (const auto& inst : instances) {
        auto mesh_shape = std::dynamic_pointer_cast<ChVisualShapeTriangleMesh>(inst.shape);
        ASSERT_NE(mesh_shape, nullptr);
        EXPECT_TRUE(mesh_shape->IsMutable());
        EXPECT_FALSE(mesh_shape->GetMaterials().empty());
        ASSERT_NE(mesh_shape->GetMesh(), nullptr);
        EXPECT_EQ(mesh_shape->GetMesh()->GetNumVertices(), 4u);
        EXPECT_EQ(mesh_shape->GetMesh()->GetNumTriangles(), 4u);
        EXPECT_NEAR((inst.frame.GetPos() - offset.GetPos()).Length(), 0.0, 1e-12);
    }
}
