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

#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChLinkRevoluteSpherical.h"
#include "chrono/physics/ChSystemNSC.h"

using namespace chrono;

namespace {

TEST(RevoluteSphericalJacobian, ConstraintJacobiansMatchCentralFiniteDifferences) {
    ChSystemNSC sys;

    auto body1 = chrono_types::make_shared<ChBody>();
    body1->SetPos(ChVector3d(0.3, -0.4, 0.2));
    body1->SetRot(QuatFromAngleAxis(0.65, ChVector3d(1.0, 2.0, -1.5).GetNormalized()));
    sys.AddBody(body1);

    auto body2 = chrono_types::make_shared<ChBody>();
    body2->SetPos(ChVector3d(1.7, 0.5, -0.3));
    body2->SetRot(QuatFromAngleAxis(-0.8, ChVector3d(-0.5, 1.0, 2.0).GetNormalized()));
    sys.AddBody(body2);

    auto link = chrono_types::make_shared<ChLinkRevoluteSpherical>();
    const ChVector3d pos1_loc(0.25, -0.35, 0.15);
    const ChVector3d dir1_loc = ChVector3d(0.3, 0.7, -0.6).GetNormalized();
    const ChVector3d pos2_loc(-0.2, 0.4, 0.3);
    link->Initialize(body1, body2, true, pos1_loc, dir1_loc, pos2_loc, true);
    sys.AddLink(link);

    sys.Setup();
    sys.Update();
    body1->Variables().SetOffset(0);
    body2->Variables().SetOffset(6);

    const unsigned int off1 = 0;
    const unsigned int off2 = 6;
    const int ncoords = 12;

    // Extract analytical Jacobian rows via R = Cq^T * L for L = (1, 0) and (0, 1).
    ChMatrixDynamic<double> Cq_ana(2, 12);
    for (int row = 0; row < 2; ++row) {
        ChVectorDynamic<> L(2);
        L.setZero();
        L(row) = 1.0;
        ChVectorDynamic<> R(ncoords);
        R.setZero();
        static_cast<ChPhysicsItem&>(*link).IntLoadResidual_CqL(0, R, L, 1.0);
        Cq_ana.block<1, 6>(row, 0) = R.segment(off1, 6).transpose();
        Cq_ana.block<1, 6>(row, 6) = R.segment(off2, 6).transpose();
    }

    // Compute central finite-difference Jacobian wrt body1/body2 world pos and local angle increments.
    const double eps = 1e-7;
    const ChVector3d p1_0 = body1->GetPos();
    const ChQuaterniond q1_0 = body1->GetRot();
    const ChVector3d p2_0 = body2->GetPos();
    const ChQuaterniond q2_0 = body2->GetRot();

    auto eval_C = [&]() {
        link->Update(0.0, UpdateFlags::UPDATE_ALL);
        return link->GetConstraintViolation();
    };

    ChMatrixDynamic<double> Cq_fd(2, 12);
    for (int k = 0; k < 3; ++k) {
        ChVector3d dp(0, 0, 0);
        dp[k] = eps;

        // Body 1 translation
        body1->SetPos(p1_0 + dp);
        ChVectorDynamic<> Cp = eval_C();
        body1->SetPos(p1_0 - dp);
        ChVectorDynamic<> Cm = eval_C();
        body1->SetPos(p1_0);
        Cq_fd.col(k) = (Cp - Cm) / (2.0 * eps);

        // Body 1 local rotation
        ChVector3d axis(0, 0, 0);
        axis[k] = 1.0;
        body1->SetRot(q1_0 * QuatFromAngleAxis(eps, axis));
        Cp = eval_C();
        body1->SetRot(q1_0 * QuatFromAngleAxis(-eps, axis));
        Cm = eval_C();
        body1->SetRot(q1_0);
        Cq_fd.col(3 + k) = (Cp - Cm) / (2.0 * eps);

        // Body 2 translation
        body2->SetPos(p2_0 + dp);
        Cp = eval_C();
        body2->SetPos(p2_0 - dp);
        Cm = eval_C();
        body2->SetPos(p2_0);
        Cq_fd.col(6 + k) = (Cp - Cm) / (2.0 * eps);

        // Body 2 local rotation
        body2->SetRot(q2_0 * QuatFromAngleAxis(eps, axis));
        Cp = eval_C();
        body2->SetRot(q2_0 * QuatFromAngleAxis(-eps, axis));
        Cm = eval_C();
        body2->SetRot(q2_0);
        Cq_fd.col(9 + k) = (Cp - Cm) / (2.0 * eps);
    }

    for (int row = 0; row < 2; ++row) {
        for (int col = 0; col < 12; ++col) {
            EXPECT_NEAR(Cq_ana(row, col), Cq_fd(row, col), 1e-6)
                << "Mismatch at constraint row " << row << ", col " << col;
        }
    }
}

}  // namespace
