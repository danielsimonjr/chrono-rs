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
// Author: Radu Serban
// =============================================================================
//
// Unit test for consistency of the REF and COM frames of a ChBodyAuxRef when
// setting body position and velocity.
//
// =============================================================================

#include "gtest/gtest.h"

#include "chrono/physics/ChBodyAuxRef.h"
#include "chrono/physics/ChSystemNSC.h"

using namespace chrono;

static const double tol = 1e-10;

static void TestVector(const ChVector3d& v1, const ChVector3d& v2) {
    ASSERT_NEAR(v1.x(), v2.x(), tol);
    ASSERT_NEAR(v1.y(), v2.y(), tol);
    ASSERT_NEAR(v1.z(), v2.z(), tol);
}

// Check that the stored REF frame is consistent with the COM frame (i.e., what ChBodyAuxRef::Update would compute).
static void CheckRefFrame(const ChBodyAuxRef& body) {
    ChFrameMoving<> expected = body.TransformLocalToParent(ChFrameMoving<>(body.GetFrameRefToCOM()));
    const auto& ref = body.GetFrameRefToAbs();
    TestVector(ref.GetPos(), expected.GetPos());
    TestVector(ref.GetPosDt(), expected.GetPosDt());
    TestVector(ref.GetAngVelParent(), expected.GetAngVelParent());
    TestVector(ref.GetAngVelParent(), body.GetAngVelParent());
}

// Test a case with REF at origin, COM offset along x, body spinning about z so that the REF point is at rest.
TEST(ChBodyAuxRef, velocity_setters) {
    ChSystemNSC sys;
    auto body = chrono_types::make_shared<ChBodyAuxRef>();
    sys.AddBody(body);

    body->SetFrameCOMToRef(ChFramed(ChVector3d(27.3, 0, 0)));
    body->SetFrameRefToAbs(ChFramed());
    body->SetLinVel(ChVector3d(0, 28.665, 0));
    body->SetAngVelParent(ChVector3d(0, 0, 1.05));

    CheckRefFrame(*body);
    TestVector(body->GetFrameRefToAbs().GetPosDt(), VNULL);

    sys.Setup();
    sys.Update(sys.GetChTime());
    CheckRefFrame(*body);
    TestVector(body->GetFrameRefToAbs().GetPosDt(), VNULL);
}

// Check that setting the body position after its velocity does not discard the REF frame velocity.
TEST(ChBodyAuxRef, position_after_velocity) {
    auto body = chrono_types::make_shared<ChBodyAuxRef>();
    body->SetFrameCOMToRef(ChFramed(ChVector3d(1, 2, 3), QuatFromAngleZ(0.3)));
    body->SetLinVel(ChVector3d(1, -2, 0.5));
    body->SetAngVelLocal(ChVector3d(0.2, -0.4, 1.1));
    CheckRefFrame(*body);

    body->SetFrameRefToAbs(ChFramed(ChVector3d(-1, 0, 4), QuatFromAngleX(0.7)));
    CheckRefFrame(*body);

    body->SetFrameCOMToAbs(ChFramed(ChVector3d(2, 1, 0), QuatFromAngleY(-0.2)));
    CheckRefFrame(*body);

    body->SetPos(ChVector3d(5, 5, 5));
    CheckRefFrame(*body);

    body->SetRot(QuatFromAngleZ(1.2));
    CheckRefFrame(*body);
}

// Read the cached frame through the public API before running a second Update.
TEST(ChBodyAuxRef, acceleration_setters) {
    ChBodyAuxRef body;
    body.SetFrameRefToCOM(ChFramed(VECT_X, QUNIT));
    ChFrameMoving<>& base = body;
    base.SetPosDt2({1, 2, 3});
    base.SetAngAccParent({0, 0, 5});
    TestVector(body.GetFrameRefToAbs().GetPosDt2(), {1, 7, 3});
    TestVector(body.GetFrameRefToAbs().GetAngAccParent(), {0, 0, 5});

    body.SetRot(QuatFromAngleZ(CH_PI_2));
    body.SetAngVelParent({0, 0, 2});
    base.SetAngAccLocal(VNULL);
    auto check = [&](const ChVector3d& acc, const ChVector3d& alpha) {
        const auto& ref = body.GetFrameRefToAbs();
        TestVector(ref.GetPos(), VECT_Y);
        TestVector(ref.GetPosDt(), -2 * VECT_X);
        TestVector(ref.GetPosDt2(), acc + Vcross(alpha, VECT_Y) - 4 * VECT_Y);
        TestVector(ref.GetAngAccParent(), alpha);
        TestVector(body.GetFrameRefToCOM().GetPos(), VECT_X);
    };
    check({1, 2, 3}, VNULL);
    base.SetLinAcc({-1, 4, 2});
    check({-1, 4, 2}, VNULL);
    base.SetPosDt2({2, 8, 1});
    check({2, 8, 1}, VNULL);
    base.SetAngAccLocal({0, -3, 0});
    check({2, 8, 1}, {3, 0, 0});
    base.SetAngAccParent({0, 0, -2});
    check({2, 8, 1}, {0, 0, -2});
    // For |omega| = 2, the component of q'' along q is -q.
    auto q = body.GetRot();
    base.SetRotDt2(ChQuaterniond(0, 0, 0, 2) * q - q);
    check({2, 8, 1}, {0, 0, 4});
    base.SetCoordsysDt2(ChCoordsysd(VECT_X, -q));
    check(VECT_X, VNULL);
}

TEST(ChBodyAuxRef, acceleration_after_step) {
    ChSystemNSC sys;
    auto aux = chrono_types::make_shared<ChBodyAuxRef>();
    auto plain = chrono_types::make_shared<ChBody>();
    aux->SetFrameRefToCOM(ChFramed(VECT_X, QUNIT));
    sys.AddBody(aux);
    sys.AddBody(plain);

    for (double az : {-2., 4., 0.}) {
        sys.SetGravitationalAcceleration(az * VECT_Z);
        sys.Update(sys.GetChTime(), UpdateFlags::UPDATE_ALL);
        ASSERT_TRUE(sys.DoStepDynamics(0.125));
        TestVector(plain->GetFrameRefToAbs().GetPosDt2(), az * VECT_Z);
        TestVector(aux->GetPosDt2(), az * VECT_Z);
        TestVector(aux->GetFrameRefToAbs().GetPosDt2(), az * VECT_Z);
        aux->Update(sys.GetChTime(), UpdateFlags::UPDATE_ALL);
        TestVector(aux->GetFrameRefToAbs().GetPosDt2(), az * VECT_Z);
    }
}

TEST(ChBodyAuxRef, reference_offset_change) {
    ChBodyAuxRef body;
    body.SetPos({3, 0, 0});
    body.SetAngVelParent({0, 0, 2});
    body.SetAngAccParent(VNULL);
    body.SetFrameCOMToAbs(ChFramed(3 * VECT_X, QUNIT));
    body.SetFrameRefToCOM(ChFramed(VECT_X, QuatFromAngleZ(CH_PI_2)));
    const auto& ref = body.GetFrameRefToAbs();
    TestVector(ref.GetPos(), 4 * VECT_X);
    TestVector(ref.GetRot().Rotate(VECT_X), VECT_Y);
    TestVector(ref.GetPosDt(), 2 * VECT_Y);
    TestVector(ref.GetPosDt2(), -4 * VECT_X);
    TestVector(body.GetPos(), 3 * VECT_X);
    TestVector(body.GetAngVelParent(), 2 * VECT_Z);

    body.SetFrameRefToCOM(ChFramed(-0.5 * VECT_X, QUNIT));
    TestVector(ref.GetPos(), 2.5 * VECT_X);
    TestVector(ref.GetPosDt(), -VECT_Y);
    TestVector(ref.GetPosDt2(), 2 * VECT_X);
    body.Update(0, UpdateFlags::UPDATE_ALL);
    TestVector(ref.GetPos(), 2.5 * VECT_X);
    TestVector(ref.GetPosDt(), -VECT_Y);
    TestVector(ref.GetPosDt2(), 2 * VECT_X);
}
