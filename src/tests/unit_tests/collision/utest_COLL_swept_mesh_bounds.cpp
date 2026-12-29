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

#include "chrono/collision/ChCollisionShapeSphere.h"
#include "chrono/collision/ChCollisionShapeTriangleMesh.h"
#include "chrono/geometry/ChTriangleMeshConnected.h"
#include "chrono/geometry/ChTriangleMeshSoup.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/utils/ChBodyGeometry.h"
#include "gtest/gtest.h"

using namespace chrono;

namespace {

utils::ChBodyGeometry Floor(double radius) {
    auto mesh = chrono_types::make_shared<ChTriangleMeshConnected>();
    mesh->GetCoordsVertices() = {{-0.5, -0.5, 0.1}, {0.5, -0.5, 0.1}, {0.5, 0.5, 0.1}, {-0.5, 0.5, 0.1}};
    mesh->GetIndicesVertices() = {{0, 1, 2}, {0, 2, 3}};
    utils::ChBodyGeometry floor;
    floor.materials.emplace_back();
    floor.coll_meshes.emplace_back(ChVector3d(0.05, 0.03, 0.049), QuatFromAngleZ(CH_PI_2), mesh, 0.5, radius, 0);
    return floor;
}

void CheckBounds(const ChAABB& b, double r) {
    const ChVector3d lo(-0.2, -0.22, 0.099);
    const ChVector3d hi(0.3, 0.28, 0.099);
    for (int i = 0; i < 3; ++i) {
        EXPECT_NEAR(b.min[i], lo[i] - r, 1e-14);
        EXPECT_NEAR(b.max[i], hi[i] + r, 1e-14);
    }
}

TEST(SweptMeshBounds, LocalShapeAndBody) {
    EXPECT_TRUE(ChCollisionShapeTriangleMesh().GetBoundingBox().IsInverted());
    for (double radius : {-0.001, 0., 0.001}) {
        auto floor = Floor(radius);
        auto body = chrono_types::make_shared<ChBody>();
        floor.CreateCollisionShapes(body, 0, ChContactMethod::SMC);
        auto model = body->GetCollisionModel();
        const double r = radius > 0 ? radius : 0;
        CheckBounds(model->GetShapeInstance(0).shape->GetBoundingBox(), r);
        CheckBounds(model->GetBoundingBox(true), r);
        CheckBounds(floor.CalculateAABB(), r);
        CheckBounds(floor.coll_meshes[0].trimesh->GetBoundingBox(), 0);

        floor.coll_spheres.emplace_back(ChVector3d(1, 0, 0.099), 0.01, 0);
        const auto combined = floor.CalculateAABB();
        EXPECT_DOUBLE_EQ(combined.max.x(), 1.01);
        EXPECT_NEAR(combined.min.x(), -0.2 - r, 1e-14);
    }
}

TEST(SweptMeshBounds, TriangleSoup) {
    auto soup = chrono_types::make_shared<ChTriangleMeshSoup>();
    auto mat = chrono_types::make_shared<ChContactMaterialSMC>();
    ChCollisionShapeTriangleMesh shape(mat, soup, false, false, 0.001);
    EXPECT_TRUE(shape.GetBoundingBox().IsInverted());
    auto mesh = Floor(0).coll_meshes[0].trimesh;
    for (unsigned int i = 0; i < mesh->GetNumTriangles(); ++i)
        soup->AddTriangle(mesh->GetTriangle(i));
    CheckBounds(shape.GetBoundingBox(), 0.001);
}

// A sphere 0.5 mm above the raw plane contacts a 1 mm layer. A gap larger
// than that layer stays open, guarding against applying the radius twice.
TEST(SweptMeshBounds, PositiveGapContact) {
    for (double radius : {0., 0.001}) {
        for (double gap : {0.0005, 0.0015}) {
            ChSystemSMC sys;
            sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
            auto floor = Floor(radius);
            auto base = chrono_types::make_shared<ChBody>();
            base->SetFixed(true);
            floor.CreateCollisionShapes(base, 0, ChContactMethod::SMC);
            sys.AddBody(base);

            auto sphere = chrono_types::make_shared<ChBody>();
            sphere->SetPos({0.2, 0.04, 0.199 + gap});
            auto mat = chrono_types::make_shared<ChContactMaterialSMC>();
            sphere->AddCollisionShape(chrono_types::make_shared<ChCollisionShapeSphere>(mat, 0.1));
            sphere->EnableCollision(true);
            sys.AddBody(sphere);

            const bool overlaps = floor.CalculateAABB().max.z() >= sphere->GetPos().z() - 0.1;
            EXPECT_EQ(overlaps, gap < radius);
            sys.DoStepDynamics(1e-4);
            EXPECT_EQ(sys.GetNumContacts(), gap < radius ? 1 : 0);
        }
    }
}

}  // namespace
