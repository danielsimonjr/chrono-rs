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

#include "chrono/physics/ChLinkLockScrew.h"
#include "chrono/physics/ChSystemNSC.h"

#include <cmath>

using namespace chrono;

namespace {

constexpr double tol = 1e-12;

void CheckHelix(double theta, double tau) {
    ChSystemNSC system;
    auto guide = chrono_types::make_shared<ChBody>();
    auto screw = chrono_types::make_shared<ChBody>();
    guide->SetFixed(true);
    system.AddBody(guide);
    system.AddBody(screw);
    auto link = chrono_types::make_shared<ChLinkLockScrew>();
    link->SetTransmissionRatio(tau);
    link->Initialize(screw, guide, ChFramed());
    system.AddLink(link);
    system.Setup();

    auto update = [&](double omega, double alpha, double offset) {
        SCOPED_TRACE(::testing::Message() << "angle " << theta << ", ratio " << tau << ", speed " << omega << ", acceleration " << alpha << ", offset " << offset);
        screw->SetPos({0, 0, tau * theta});
        screw->SetPosDt({0, 0, tau * omega});
        screw->SetPosDt2({0, 0, tau * alpha + offset});
        screw->SetRot(QuatFromAngleZ(theta));
        screw->SetAngVelLocal({0, 0, omega});
        screw->SetAngAccLocal({0, 0, alpha});
        system.Update(0., UpdateFlags::UPDATE_ALL);
        EXPECT_NEAR(link->GetConstraintViolation()(2), 0., tol);
        EXPECT_NEAR(link->GetConstraintViolationDt()(2), 0., tol);
        EXPECT_NEAR(link->GetConstraintViolationDt2()(2), offset, tol);

        // The fixed guide and centered attachments leave only the curvature
        // of the half-angle function in the acceleration right-hand side.
        const double half = theta / 2;
        const double factor = std::abs(std::cos(half)) < 0.707 ? -1 / std::tan(half) : std::tan(half);
        double qc = link->GetQc()(2);
        EXPECT_NEAR(qc, tau * omega * omega * factor / 2, tol);
        return qc;
    };

    update(0, 0, 0);
    double unit = update(1, 0, 0);
    EXPECT_NEAR(update(-1, 0, 0), unit, tol);
    EXPECT_NEAR(update(2, -0.75, 0), 4 * unit, tol);
    update(3, 0, 0);
    update(-2, 0.5, 0.125);
}

TEST(ScrewAcceleration, SineBranch) {
    for (double tau : {-0.1, 0.1})
        for (double angle : {0., 0.8, -0.8, 1.56, 5.5, -7.1})
            CheckHelix(angle, tau);
}

TEST(ScrewAcceleration, CosineBranch) {
    for (double tau : {-0.1, 0.1})
        for (double angle : {1.58, 2.2, -2.2})
            CheckHelix(angle, tau);
}

void CheckReactions(double tau, bool offset) {
    ChSystemNSC sys;
    auto a = chrono_types::make_shared<ChBody>();
    auto b = chrono_types::make_shared<ChBody>();
    sys.AddBody(a);
    sys.AddBody(b);
    auto joint = chrono_types::make_shared<ChLinkLockScrew>();
    joint->SetTransmissionRatio(tau);
    ChFramed marker = offset ? ChFramed({0.2, -0.3, 0.4}, QuatFromAngleY(0.7)) : ChFramed();
    joint->Initialize(a, b, marker);
    sys.AddLink(joint);
    sys.Setup();

    for (double theta : {0., 0.8, 2.2, -2.2, 5.5}) {
        SCOPED_TRACE(::testing::Message() << "angle " << theta << ", ratio " << tau << ", offset " << offset);
        ChFramed relative({0., 0., tau * theta}, QuatFromAngleZ(theta));
        if (offset) {
            // A small tilt makes the axial row contribute a transverse couple as well.
            relative.SetPos({0.03, -0.04, tau * theta});
            relative.SetRot(relative.GetRot() * QuatFromAngleX(0.06));
            b->SetRot(QuatFromAngleX(-0.4));
        }
        ChFramed pose = ChFramed(b->GetPos(), b->GetRot()) * marker * relative * marker.GetInverse();
        a->SetPos(pose.GetPos());
        a->SetRot(pose.GetRot());
        sys.Update(0., UpdateFlags::UPDATE_ALL);
        sys.DescriptorPrepareInject();
        sys.LoadConstraintJacobians();
        auto& rows = sys.GetSystemDescriptor()->GetConstraints();
        ASSERT_EQ(rows.size(), 5u);

        ChVectorDynamic<> lambda(5), residual(12);
        auto check = [&]() {
            auto first = joint->GetReaction1();
            auto second = joint->GetReaction2();
            const auto check_center = [&](int start, const ChWrenchd& local, const ChBody& body) {
                auto world = body.GetRot().Rotate(local.force);
                for (int i = 0; i < 3; ++i) {
                    EXPECT_NEAR(world[i], residual(start + i), tol);
                    EXPECT_NEAR(local.torque[i], residual(start + i + 3), tol);
                }
            };
            check_center(0, joint->GetFrame1Rel().TransformWrenchLocalToParent(first), *a);
            check_center(6, joint->GetFrame2Rel().TransformWrenchLocalToParent(second), *b);
            if (!offset) {
                EXPECT_NEAR(second.force.z(), -lambda(2), tol);
                EXPECT_NEAR(second.torque.z(), tau * lambda(2), tol);
                EXPECT_NEAR(first.torque.z(), -tau * lambda(2), tol);
                // Virtual power for compatible motion at 3 rad/s.
                EXPECT_NEAR(first.force.z() * tau * 3 + first.torque.z() * 3, 0., tol);
            }
        };
        for (int load = 0; load < 3; ++load) {
            lambda.setZero();
            if (load == 0)
                lambda(2) = 20;
            if (load == 1)
                lambda << 3, -4, -12, 5, -6;
            residual.setZero();
            sys.LoadResidual_CqL(residual, lambda, 1.);
            for (int i = 0; i < 5; ++i)
                rows[i]->SetLagrangeMultiplier(0.5 * lambda(i));
            for (int repeat = 0; repeat < 2; ++repeat) {
                sys.StateScatterReactions(lambda);
                check();
                static_cast<ChPhysicsItem&>(*joint).ConstraintsFetch_react(2.);
                check();
            }
        }
    }
}

TEST(ScrewReaction, Centered) {
    for (double tau : {-0.1, 0.1})
        CheckReactions(tau, false);
}

TEST(ScrewReaction, RotatedAndOffset) {
    for (double tau : {-0.1, 0.1})
        CheckReactions(tau, true);
}

}  // namespace
