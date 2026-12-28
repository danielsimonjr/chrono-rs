// Copyright (c) 2026 projectchrono.org. BSD license, see LICENSE.

#include "gtest/gtest.h"

#include "chrono/ChConfig.h"
#ifdef CHRONO_MULTICORE
    #include "chrono/collision/multicore/ChCollisionUtils.h"
#endif
#include "chrono/geometry/ChCone.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/utils/ChUtilsGenerators.h"

using namespace chrono;

TEST(Cone, centroid_and_midpoint) {
    for (double radius : {0.25, 1., 2.}) {
        for (double height : {0.5, 2., 4.}) {
            const ChCone cone(radius, height);
            const ChGeometry& geometry = cone;
            // Simpson's rule integrates disk area and its cubic first moment exactly.
            double volume = 0;
            double first = 0;
            for (int i = 0; i <= 2; ++i) {
                const double t = i / 2.;
                const double r = radius * (1 - t);
                const double dv = (i == 1 ? 4 : 1) * CH_PI * r * r * height / 6;
                volume += dv;
                first += dv * (t - 0.5) * height;
            }
            EXPECT_NEAR(cone.GetVolume(), volume, 1e-12);
            EXPECT_NEAR(geometry.Barycenter().z(), first / volume, 1e-12);
            EXPECT_EQ(cone.Barycenter(), ChVector3d(0, 0, -height / 4));
            const auto bounds = cone.GetBoundingBox();
            EXPECT_EQ(bounds.min, ChVector3d(-radius, -radius, -height / 2));
            EXPECT_EQ(bounds.max, ChVector3d(radius, radius, height / 2));
#ifdef CHRONO_MULTICORE
            const real3 size(radius, 0, height / 2);
            EXPECT_EQ(mc_utils::GetSupportPoint_Cone(size, real3(0, 0, 1)).z, height / 2);
            EXPECT_EQ(mc_utils::GetSupportPoint_Cone(size, real3(0, 0, -1)).z, -height / 2);
            EXPECT_EQ(mc_utils::GetSupportPoint_Cone(size, real3(1, 0, 0)).x, radius);
#endif
        }
    }
}

TEST(Cone, generated_body_keeps_sampled_shape_position) {
    ChSystemNSC system;
    utils::ChGenerator generator(&system);
    auto ingredient = generator.AddMixtureIngredient(utils::MixtureType::CONE, 1.);
    ingredient->SetDefaultSize(ChVector3d(1, 0, 4));
    ingredient->SetDefaultDensity(2.);
    const ChVector3d sample(3, -2, 5);
    generator.CreateObjectsBox(ChVector3d(5, 5, 5), sample, VNULL);
    ASSERT_EQ(system.GetBodies().size(), 1u);
    auto body = system.GetBodies()[0];
    EXPECT_EQ(body->GetPos(), ChVector3d(3, -2, 4));
    const auto collision = body->GetCollisionModel()->GetShapeInstance(0).frame;
    const auto visual = body->GetVisualModel()->GetShapeFrame(0);
    EXPECT_EQ(body->TransformPointLocalToParent(collision.GetPos()), sample);
    EXPECT_EQ(body->TransformPointLocalToParent(visual.GetPos()), sample);

    const ChCone cone(1., 4.);
    EXPECT_NEAR(body->GetMass(), 2 * cone.GetVolume(), 1e-12);
    const auto central = body->GetInertiaXX() / body->GetMass();
    EXPECT_NEAR((central - ChVector3d(0.75, 0.75, 0.3)).Length(), 0., 1e-12);
    const auto midpoint = cone.GetGyration();
    EXPECT_NEAR(midpoint(0, 0), central.x() + 1., 1e-12);
    EXPECT_NEAR(midpoint(1, 1), central.y() + 1., 1e-12);
    EXPECT_NEAR(midpoint(2, 2), central.z(), 1e-12);
}
