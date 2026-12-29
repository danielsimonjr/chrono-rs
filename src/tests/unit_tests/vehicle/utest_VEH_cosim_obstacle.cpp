// Copyright (c) 2026 projectchrono.org. BSD license, see LICENSE.

#include "gtest/gtest.h"

#include "chrono/assets/ChVisualShapeTriangleMesh.h"
#include "chrono/collision/ChCollisionShapeTriangleMesh.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono_vehicle/cosim/terrain/ChVehicleCosimTerrainNodeChrono.h"

using namespace chrono;
using namespace chrono::vehicle;

namespace {

// Exercise the terrain conversion without constructing a node or starting MPI.
struct Terrain : ChVehicleCosimTerrainNodeChrono {
    using ChVehicleCosimTerrainNodeChrono::CreateObstacleBody;
};

std::shared_ptr<ChTriangleMeshConnected> Cube(const ChVector3d& center) {
    auto mesh = chrono_types::make_shared<ChTriangleMeshConnected>();
    for (int i = 0; i < 8; ++i) {
        mesh->GetCoordsVertices().push_back(center + ChVector3d((i & 1) - 0.5, ((i >> 1) & 1) - 0.5, (i >> 2) - 0.5));
    }
    mesh->GetIndicesVertices() = {{0, 2, 3}, {0, 3, 1}, {4, 5, 7}, {4, 7, 6},
                                  {0, 1, 5}, {0, 5, 4}, {2, 6, 7}, {2, 7, 3},
                                  {0, 4, 6}, {0, 6, 2}, {1, 3, 7}, {1, 7, 5}};
    return mesh;
}

constexpr double tol = 1e-12;

TEST(CosimObstacle, mesh_and_body_frames) {
    const ChVector3d world_center(1, 0, 0);
    const ChVector3d domain_offset(0.25, 0, 0.125);
    for (const auto& rotation : {QUNIT, QuatFromAngleZ(CH_PI_2)}) {
        for (const auto& center : {VNULL, ChVector3d(1, 0, 0)}) {
            Terrain::RigidObstacle obstacle;
            obstacle.m_mesh_filename = "cube.obj";
            obstacle.m_density = 1;
            obstacle.m_init_pos = world_center - rotation.Rotate(center);
            obstacle.m_init_rot = rotation;
            obstacle.m_oobb_center = center + domain_offset;
            for (double arm : {0., 0.5}) {
                auto mesh = Cube(center);
                const auto vertices = mesh->GetCoordsVertices();
                utils::ChBodyGeometry fsi;
                auto [body, mesh_to_body] = Terrain::CreateObstacleBody(obstacle, mesh, ChContactMethod::NSC, 0.01, &fsi);
                EXPECT_NEAR(body->GetMass(), 1., tol);
                EXPECT_NEAR((body->GetInertia() - ChMatrix33d(1. / 6.)).norm(), 0., tol);
                EXPECT_NEAR((body->GetPos() - world_center).Length(), 0., tol);
                const auto domain = mesh_to_body.TransformPointLocalToParent(obstacle.m_oobb_center);
                EXPECT_NEAR((domain - domain_offset).Length(), 0., tol);

                const auto& visual = body->GetVisualModel()->GetShapeInstances().at(0);
                const auto& collision = body->GetCollisionModel()->GetShapeInstance(0);
                auto vis = std::dynamic_pointer_cast<ChVisualShapeTriangleMesh>(visual.shape);
                auto shape = std::dynamic_pointer_cast<ChCollisionShapeTriangleMesh>(collision.shape);
                ASSERT_TRUE(vis);
                ASSERT_TRUE(shape);
                const auto& boundary = fsi.coll_meshes.at(0);
                EXPECT_EQ(boundary.trimesh, shape->GetMesh());
                EXPECT_EQ(boundary.int_point, VNULL);
                for (size_t i = 0; i < vertices.size(); ++i) {
                    const auto expected = obstacle.m_init_pos + rotation.Rotate(vertices[i]);
                    const auto v = vis->GetMesh()->GetCoordsVertices()[i];
                    const auto c = boundary.trimesh->GetCoordsVertices()[i];
                    EXPECT_NEAR(((body->GetFrameRefToAbs() * visual.frame) * v - expected).Length(), 0., tol);
                    EXPECT_NEAR(((body->GetFrameRefToAbs() * collision.frame) * c - expected).Length(), 0., tol);
                    EXPECT_NEAR((body->TransformPointLocalToParent(c) - expected).Length(), 0., tol);
                }

                ChSystemNSC system;
                system.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
                system.SetGravitationalAcceleration(VNULL);
                system.AddBody(body);
                body->AccumulateForce(body->AddAccumulator(), VECT_Z, world_center + arm * VECT_X, false);
                system.DoStepDynamics(1e-4);
                // Check the bound collision representation too (Bullet uses single precision).
                const auto bbox = body->GetCollisionModel()->GetBoundingBox();
                EXPECT_NEAR((bbox.Center() - world_center).Length(), 0., 1e-6);
                EXPECT_NEAR((body->GetPosDt2() - VECT_Z).Length(), 0., tol);
                EXPECT_NEAR((body->GetAngAccParent() + (6 * arm) * VECT_Y).Length(), 0., tol);
            }
        }
    }
}

}  // namespace
