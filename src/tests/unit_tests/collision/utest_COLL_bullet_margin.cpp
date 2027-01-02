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
//
// Unit test verifying that ChCollisionModelBullet::Populate passes the clamped
// per-shape safe margin (envelope + clamped_safe_margin) to Bullet shapes so
// thin shapes do not receive negative core extents.
//
// =============================================================================

#include "gtest/gtest.h"

#include "chrono/collision/ChCollisionModel.h"
#include "chrono/collision/ChCollisionShapeBarrel.h"
#include "chrono/collision/ChCollisionShapeBox.h"
#include "chrono/collision/ChCollisionShapeCapsule.h"
#include "chrono/collision/ChCollisionShapeCylinder.h"
#include "chrono/collision/ChCollisionShapeRoundedBox.h"
#include "chrono/collision/ChCollisionShapeRoundedCylinder.h"
#include "chrono/collision/bullet/BulletCollision/CollisionDispatch/cbtCollisionWorld.h"
#include "chrono/collision/bullet/BulletCollision/CollisionShapes/cbtConvexInternalShape.h"
#include "chrono/collision/bullet/ChCollisionSystemBullet.h"
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChContactMaterialNSC.h"
#include "chrono/physics/ChSystemNSC.h"

using namespace chrono;

namespace {

struct PopulatedShape {
    std::shared_ptr<ChSystemNSC> sys;
    std::shared_ptr<ChBody> body;
    const cbtConvexInternalShape* bt_shape = nullptr;
};

PopulatedShape PopulateSingleShape(std::shared_ptr<ChCollisionShape> shape, float envelope, float safe_margin) {
    PopulatedShape out;
    out.sys = chrono_types::make_shared<ChSystemNSC>();
    out.sys->SetCollisionSystemType(ChCollisionSystem::Type::BULLET);

    out.body = chrono_types::make_shared<ChBody>();
    auto model = chrono_types::make_shared<ChCollisionModel>();
    model->SetEnvelope(envelope);
    model->SetSafeMargin(safe_margin);
    model->AddShape(shape);
    out.body->AddCollisionModel(model);
    out.body->EnableCollision(true);
    out.sys->AddBody(out.body);
    out.sys->GetCollisionSystem()->BindAll();

    auto coll_sys = std::dynamic_pointer_cast<ChCollisionSystemBullet>(out.sys->GetCollisionSystem());
    EXPECT_NE(coll_sys, nullptr);
    if (!coll_sys)
        return out;
    auto* world = coll_sys->GetBulletCollisionWorld();
    EXPECT_EQ(world->getNumCollisionObjects(), 1);
    if (world->getNumCollisionObjects() != 1)
        return out;
    auto* obj = world->getCollisionObjectArray()[0];
    out.bt_shape = static_cast<const cbtConvexInternalShape*>(obj->getCollisionShape());
    return out;
}

}  // namespace

TEST(BulletShapeMargin, ThinBoxUsesClampedMarginAndPositiveCore) {
    const float envelope = 0.01f;
    const float safe_margin = 0.05f;
    auto mat = chrono_types::make_shared<ChContactMaterialNSC>();
    auto shape = chrono_types::make_shared<ChCollisionShapeBox>(mat, 1.0, 1.0, 0.02);

    auto res = PopulateSingleShape(shape, envelope, safe_margin);
    ASSERT_NE(res.bt_shape, nullptr);

    const double expected_safe = 0.1 * 0.02;  // 0.002
    const double expected_margin = envelope + expected_safe;
    EXPECT_NEAR(res.body->GetCollisionModel()->GetSafeMargin(), expected_safe, 1e-6);
    EXPECT_NEAR(res.bt_shape->getMargin(), expected_margin, 1e-6);

    const auto& core = res.bt_shape->getImplicitShapeDimensions();
    EXPECT_GT(core.x(), 0.0);
    EXPECT_GT(core.y(), 0.0);
    EXPECT_GT(core.z(), 0.0);
    EXPECT_NEAR(core.z(), 0.01 - expected_safe, 1e-6);
}

TEST(BulletShapeMargin, ThinCylinderUsesClampedMarginAndPositiveCore) {
    const float envelope = 0.01f;
    const float safe_margin = 0.05f;
    auto mat = chrono_types::make_shared<ChContactMaterialNSC>();
    auto shape = chrono_types::make_shared<ChCollisionShapeCylinder>(mat, 0.5, 0.02);

    auto res = PopulateSingleShape(shape, envelope, safe_margin);
    ASSERT_NE(res.bt_shape, nullptr);

    const double expected_safe = 0.2 * 0.01;  // 0.002
    const double expected_margin = envelope + expected_safe;
    EXPECT_NEAR(res.body->GetCollisionModel()->GetSafeMargin(), expected_safe, 1e-6);
    EXPECT_NEAR(res.bt_shape->getMargin(), expected_margin, 1e-6);

    const auto& core = res.bt_shape->getImplicitShapeDimensions();
    EXPECT_GT(core.x(), 0.0);
    EXPECT_GT(core.y(), 0.0);
    EXPECT_GT(core.z(), 0.0);
    EXPECT_NEAR(core.z(), 0.01 - expected_safe, 1e-6);
}

TEST(BulletShapeMargin, ThinRoundedBoxUsesClampedMarginAndPositiveCore) {
    const float envelope = 0.01f;
    const float safe_margin = 0.05f;
    auto mat = chrono_types::make_shared<ChContactMaterialNSC>();
    auto shape = chrono_types::make_shared<ChCollisionShapeRoundedBox>(mat, 1.0, 1.0, 0.02, 0.002);

    auto res = PopulateSingleShape(shape, envelope, safe_margin);
    ASSERT_NE(res.bt_shape, nullptr);

    const double expected_safe = 0.1 * 0.02;  // 0.002
    const double expected_margin = envelope + expected_safe;
    EXPECT_NEAR(res.body->GetCollisionModel()->GetSafeMargin(), expected_safe, 1e-6);
    EXPECT_NEAR(res.bt_shape->getMargin(), expected_margin, 1e-6);

    const auto& core = res.bt_shape->getImplicitShapeDimensions();
    EXPECT_GT(core.x(), 0.0);
    EXPECT_GT(core.y(), 0.0);
    EXPECT_GT(core.z(), 0.0);
    EXPECT_NEAR(core.z(), 0.01 - expected_safe, 1e-6);
}

TEST(BulletShapeMargin, ThinRoundedCylinderUsesClampedMarginAndPositiveCore) {
    const float envelope = 0.01f;
    const float safe_margin = 0.05f;
    auto mat = chrono_types::make_shared<ChContactMaterialNSC>();
    auto shape = chrono_types::make_shared<ChCollisionShapeRoundedCylinder>(mat, 0.5, 0.02, 0.002);

    auto res = PopulateSingleShape(shape, envelope, safe_margin);
    ASSERT_NE(res.bt_shape, nullptr);

    const double expected_safe = 0.2 * 0.01;  // 0.002
    const double expected_margin = envelope + expected_safe;
    EXPECT_NEAR(res.body->GetCollisionModel()->GetSafeMargin(), expected_safe, 1e-6);
    EXPECT_NEAR(res.bt_shape->getMargin(), expected_margin, 1e-6);

    const auto& core = res.bt_shape->getImplicitShapeDimensions();
    EXPECT_GT(core.x(), 0.0);
    EXPECT_GT(core.y(), 0.0);
    EXPECT_GT(core.z(), 0.0);
    EXPECT_NEAR(core.z(), 0.01 - expected_safe, 1e-6);
}

TEST(BulletShapeMargin, ThinBarrelUsesClampedMargin) {
    const float envelope = 0.01f;
    const float safe_margin = 0.05f;
    auto mat = chrono_types::make_shared<ChContactMaterialNSC>();
    auto shape = chrono_types::make_shared<ChCollisionShapeBarrel>(mat, -0.01, 0.01, 0.5, 0.5, 0.0);

    auto res = PopulateSingleShape(shape, envelope, safe_margin);
    ASSERT_NE(res.bt_shape, nullptr);

    const double expected_safe = 0.15 * 0.02;  // 0.003
    const double expected_margin = envelope + expected_safe;
    EXPECT_NEAR(res.body->GetCollisionModel()->GetSafeMargin(), expected_safe, 1e-6);
    EXPECT_NEAR(res.bt_shape->getMargin(), expected_margin, 1e-6);
}

TEST(BulletShapeMargin, ThinCapsuleKeepsPositiveCoreAndClampedModelMargin) {
    const float envelope = 0.01f;
    const float safe_margin = 0.05f;
    auto mat = chrono_types::make_shared<ChContactMaterialNSC>();
    auto shape = chrono_types::make_shared<ChCollisionShapeCapsule>(mat, 0.01, 0.02);

    auto res = PopulateSingleShape(shape, envelope, safe_margin);
    ASSERT_NE(res.bt_shape, nullptr);

    const double expected_safe = 0.2 * 0.01;  // 0.002
    EXPECT_NEAR(res.body->GetCollisionModel()->GetSafeMargin(), expected_safe, 1e-6);
    // Bullet capsules keep their entire radius + envelope as the collision margin.
    EXPECT_NEAR(res.bt_shape->getMargin(), 0.01 + envelope, 1e-6);
    const auto& core = res.bt_shape->getImplicitShapeDimensions();
    EXPECT_GT(core.x(), 0.0);
    EXPECT_GT(core.y(), 0.0);
    EXPECT_GT(core.z(), 0.0);
}
