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

#include <vector>

#include "gtest/gtest.h"

#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChContactContainerSMC.h"
#include "chrono/physics/ChSystemSMC.h"

using namespace chrono;

namespace {

const ChVector3d force(0, 8, 0);
const ChVector3d couple(2, 0, -3);

class ContactLaw : public ChSystemSMC::ChContactForceTorqueSMC {
  public:
    ChWrenchd CalculateForceTorque(const ChSystemSMC&,
                                   const ChVector3d&,
                                   const ChVector3d&,
                                   const ChVector3d&,
                                   const ChVector3d&,
                                   const ChVector3d&,
                                   const ChContactMaterialCompositeSMC&,
                                   double, double, double, double, ChContactable*, ChContactable*) const override {
        return {force, couple};
    }
};

class Reports : public ChContactContainer::ReportContactCallback {
  public:
    bool OnReportContact(const ChVector3d& pA,
                         const ChVector3d&,
                         const ChMatrix33<>& plane,
                         double,
                         double,
                         const ChVector3d& f,
                         const ChVector3d& t,
                         ChContactable* a,
                         ChContactable* b,
                         int offset) override {
        EXPECT_EQ(offset, -1);
        points.push_back(pA);
        loads.push_back({plane * f, plane * t});
        EXPECT_EQ(a, first);
        EXPECT_EQ(b, second);
        return proceed;
    }

    ChContactable* first;
    ChContactable* second;
    bool proceed = true;
    std::vector<ChVector3d> points;
    std::vector<ChWrenchd> loads;
};

TEST(SmcReport, ContactCoupleAndForceMoment) {
    ChSystemSMC sys;
    sys.SetContactForceTorqueAlgorithm(chrono_types::make_unique<ContactLaw>());
    auto a = chrono_types::make_shared<ChBody>();
    auto b = chrono_types::make_shared<ChBody>();
    a->AddCollisionModel(chrono_types::make_shared<ChCollisionModel>());
    b->AddCollisionModel(chrono_types::make_shared<ChCollisionModel>());
    b->SetPos({0, 1.99, 0});
    b->SetAngVelParent({-2, 0, 3});
    sys.AddBody(a);
    sys.AddBody(b);
    sys.Setup();

    auto contacts = sys.GetContactContainer();
    auto material = chrono_types::make_shared<ChContactMaterialSMC>();
    ChCollisionInfo centered;
    centered.modelA = a->GetCollisionModel().get();
    centered.modelB = b->GetCollisionModel().get();
    centered.vN = VECT_Y;
    centered.vpA = VECT_Y;
    centered.distance = -0.01;
    centered.vpB = centered.vpA + centered.distance * centered.vN;
    auto oblique = centered;
    oblique.vN = ChVector3d(0.6, 0.8, 0);
    oblique.vpA = ChVector3d(0.5, 1, 0);
    oblique.vpB = oblique.vpA + oblique.distance * oblique.vN;

    auto report = [&](bool proceed) {
        auto callback = chrono_types::make_shared<Reports>();
        callback->first = a.get();
        callback->second = b.get();
        callback->proceed = proceed;
        contacts->ReportAllContacts(callback);
        return callback;
    };
    for (const auto& ci : {centered, oblique}) {
        contacts->BeginAddContact();
        contacts->AddContact(ci, material, material);
        contacts->EndAddContact();
        auto callback = report(true);
        ASSERT_EQ(callback->loads.size(), 1u);
        EXPECT_TRUE(callback->loads[0].force.Equals(force, 1e-12));
        EXPECT_TRUE(callback->loads[0].torque.Equals(couple, 1e-12));

        // Only the body's total moment includes the off-center force. Both body frames are world-aligned.
        ChVectorDynamic<> residual = ChVectorDynamic<>::Zero(12);
        contacts->IntLoadResidual_F(0, residual, 1);
        auto momentA = Vcross(ci.vpA - a->GetPos(), -force) - couple;
        auto momentB = Vcross(ci.vpB - b->GetPos(), force) + couple;
        for (int i = 0; i < 3; ++i) {
            EXPECT_NEAR(residual[i], -force[i], 1e-12);
            EXPECT_NEAR(residual[i + 3], momentA[i], 1e-12);
            EXPECT_NEAR(residual[i + 6], force[i], 1e-12);
            EXPECT_NEAR(residual[i + 9], momentB[i], 1e-12);
        }
    }

    // Reuse the first slot with the built-in zero-couple law.
    sys.SetContactForceTorqueAlgorithm(chrono_types::make_unique<ChDefaultContactForceTorqueSMC>());
    contacts->BeginAddContact();
    contacts->AddContact(centered, material, material);
    contacts->AddContact(oblique, material, material);
    contacts->EndAddContact();
    auto stopped = report(false);
    ASSERT_EQ(stopped->loads.size(), 1u);
    EXPECT_EQ(stopped->points[0], centered.vpA);
    auto all = report(true);
    ASSERT_EQ(all->loads.size(), 2u);
    EXPECT_EQ(all->points[0], centered.vpA);
    EXPECT_EQ(all->points[1], oblique.vpA);
    EXPECT_EQ(all->loads[0].torque, VNULL);
    EXPECT_EQ(all->loads[1].torque, VNULL);
}

}  // namespace
