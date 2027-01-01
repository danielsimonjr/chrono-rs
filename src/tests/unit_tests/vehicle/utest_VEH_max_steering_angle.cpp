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
// Regression test for ChWheeledVehicle::GetMaxSteeringAngle guarding against
// out-of-domain asin arguments and non-positive denominators (issue #971).
//
// =============================================================================

#include <cmath>

#include "gtest/gtest.h"

#include "chrono_vehicle/wheeled_vehicle/ChWheeledVehicle.h"

using namespace chrono;
using namespace chrono::vehicle;

namespace {

class DummySuspension : public ChSuspension {
  public:
    explicit DummySuspension(double track) : ChSuspension("dummy_susp"), m_track(track) {}
    std::string GetTemplateName() const override { return "DummySuspension"; }
    bool IsSteerable() const override { return true; }
    bool IsIndependent() const override { return true; }
    double GetTrack() override { return m_track; }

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
    double m_track;
};

class DummyWheeledVehicle : public ChWheeledVehicle {
  public:
    DummyWheeledVehicle(double wheelbase, double min_turning_radius, double track)
        : ChWheeledVehicle("dummy_veh", ChContactMethod::NSC),
          m_wheelbase(wheelbase),
          m_min_turning_radius(min_turning_radius) {
        m_axles.resize(1);
        m_axles[0] = chrono_types::make_shared<ChAxle>();
        m_axles[0]->m_suspension = chrono_types::make_shared<DummySuspension>(track);
    }

    std::string GetTemplateName() const override { return "DummyWheeledVehicle"; }
    unsigned int GetNumberAxles() const override { return 1; }
    double GetWheelbase() const override { return m_wheelbase; }
    double GetMinTurningRadius() const override { return m_min_turning_radius; }

  private:
    double m_wheelbase;
    double m_min_turning_radius;
};

TEST(WheeledMaxSteeringAngle, NormalAndTightTurningRadii) {
    // Normal geometry: wheelbase / (R - 0.5 * track) = 3.0 / (10.0 - 1.0) = 1/3.
    DummyWheeledVehicle normal(3.0, 10.0, 2.0);
    EXPECT_NEAR(normal.GetMaxSteeringAngle(), std::asin(3.0 / 9.0), 1e-14);

    // Tight geometry where wheelbase > R - 0.5 * track (ratio = 4.0 / 2.5 = 1.6 > 1).
    DummyWheeledVehicle tight(4.0, 3.5, 2.0);
    double tight_angle = tight.GetMaxSteeringAngle();
    EXPECT_TRUE(std::isfinite(tight_angle));
    EXPECT_DOUBLE_EQ(tight_angle, CH_PI_2);

    // Degenerate geometry where R <= 0.5 * track (denominator <= 0).
    DummyWheeledVehicle degenerate(3.0, 0.8, 2.0);
    double deg_angle = degenerate.GetMaxSteeringAngle();
    EXPECT_TRUE(std::isfinite(deg_angle));
    EXPECT_DOUBLE_EQ(deg_angle, CH_PI_2);
}

}  // namespace
