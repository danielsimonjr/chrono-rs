// =============================================================================
// PROJECT CHRONO - http://projectchrono.org
//
// Copyright (c) 2026 projectchrono.org
// All rights reserved.
//
// Use of this source code is governed by a BSD-style license that can be found
// in the LICENSE file at the top level of the distribution and at
// http://projectchrono.org/license-chrono.txt.
// =============================================================================
//
// Regression test for ChWheeledVehicle::ApplyParkingBrake only setting
// m_parking_on when at least one non-steerable axle is locked (issue #972).
//
// =============================================================================

#include "gtest/gtest.h"

#include "chrono_vehicle/wheeled_vehicle/ChWheeledVehicle.h"

using namespace chrono;
using namespace chrono::vehicle;

namespace {

class TestSuspension : public ChSuspension {
  public:
    explicit TestSuspension(bool steerable) : ChSuspension("test_susp"), m_steerable(steerable) {
        m_body_a = chrono_types::make_shared<ChBody>();
        m_body_b = chrono_types::make_shared<ChBody>();
        m_revolute[LEFT] = chrono_types::make_shared<ChLinkLockRevolute>();
        m_revolute[RIGHT] = chrono_types::make_shared<ChLinkLockRevolute>();
        m_revolute[LEFT]->Initialize(m_body_a, m_body_b, ChFrame<>(VNULL, QUNIT));
        m_revolute[RIGHT]->Initialize(m_body_a, m_body_b, ChFrame<>(VNULL, QUNIT));
    }

    std::string GetTemplateName() const override { return "TestSuspension"; }
    bool IsSteerable() const override { return m_steerable; }
    bool IsIndependent() const override { return true; }
    double GetTrack() override { return 1.6; }

    bool IsLocked() const {
        return m_revolute[LEFT]->GetNumConstraintsBilateral() == 6 &&
               m_revolute[RIGHT]->GetNumConstraintsBilateral() == 6;
    }

  protected:
    double getSpindleRadius() const override { return 0.1; }
    double getSpindleWidth() const override { return 0.1; }
    void InitializeInertiaProperties() override { m_mass = 1.0; }
    void UpdateInertiaProperties() override {}
    void Construct(std::shared_ptr<ChChassis>,
                   std::shared_ptr<ChSubchassis>,
                   std::shared_ptr<ChSteering>,
                   const ChVector3d&,
                   double,
                   double) override {}

  private:
    bool m_steerable;
    std::shared_ptr<ChBody> m_body_a;
    std::shared_ptr<ChBody> m_body_b;
};

class TestWheeledVehicle : public ChWheeledVehicle {
  public:
    TestWheeledVehicle(std::initializer_list<bool> steerable_axles)
        : ChWheeledVehicle("test_veh", ChContactMethod::NSC) {
        for (bool steerable : steerable_axles) {
            auto axle = chrono_types::make_shared<ChAxle>();
            auto susp = chrono_types::make_shared<TestSuspension>(steerable);
            axle->m_suspension = susp;
            m_test_susp.push_back(susp);
            m_axles.push_back(axle);
        }
    }

    std::string GetTemplateName() const override { return "TestWheeledVehicle"; }
    unsigned int GetNumberAxles() const override { return static_cast<unsigned int>(m_axles.size()); }
    double GetWheelbase() const override { return 2.5; }

    std::vector<std::shared_ptr<TestSuspension>> m_test_susp;
};

TEST(WheeledParkingBrakeState, AllSteerableVehicleDoesNotReportEngaged) {
    TestWheeledVehicle all_steerable({true, true});
    EXPECT_FALSE(all_steerable.ParkingBrake());
    all_steerable.ApplyParkingBrake(true);
    EXPECT_FALSE(all_steerable.m_test_susp[0]->IsLocked());
    EXPECT_FALSE(all_steerable.m_test_susp[1]->IsLocked());
    EXPECT_FALSE(all_steerable.ParkingBrake());
}

TEST(WheeledParkingBrakeState, NonSteerableAxleEngagesAndReleases) {
    TestWheeledVehicle standard({true, false});
    EXPECT_FALSE(standard.ParkingBrake());
    standard.ApplyParkingBrake(true);
    EXPECT_FALSE(standard.m_test_susp[0]->IsLocked());
    EXPECT_TRUE(standard.m_test_susp[1]->IsLocked());
    EXPECT_TRUE(standard.ParkingBrake());

    standard.ApplyParkingBrake(false);
    EXPECT_FALSE(standard.m_test_susp[1]->IsLocked());
    EXPECT_FALSE(standard.ParkingBrake());
}

}  // namespace
