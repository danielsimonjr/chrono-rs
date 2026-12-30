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

}  // namespace
