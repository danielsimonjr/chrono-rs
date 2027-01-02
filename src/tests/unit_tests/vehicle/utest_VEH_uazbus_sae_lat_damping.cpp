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
// Regression test ensuring UAZBUS_SAEToeBarLeafspringAxle sets the rear lateral
// rotational spring damping (m_latRotSpringCBB) to KrotLatB * damping_factor
// rather than KrotLatA * damping_factor.
//
// =============================================================================

#include "gtest/gtest.h"

#include "chrono/physics/ChLinkRSDA.h"
#include "chrono_models/vehicle/uaz/UAZBUS_SAEToeBarLeafspringAxle.h"

using namespace chrono;
using namespace chrono::vehicle;
using namespace chrono::vehicle::uaz;

namespace {

class ExposedUAZSAEToeBarAxle : public UAZBUS_SAEToeBarLeafspringAxle {
  public:
    ExposedUAZSAEToeBarAxle() : UAZBUS_SAEToeBarLeafspringAxle("TestAxle") {}
    using UAZBUS_SAEToeBarLeafspringAxle::getLatTorqueFunctorA;
    using UAZBUS_SAEToeBarLeafspringAxle::getLatTorqueFunctorB;
};

}  // namespace

TEST(UAZSAEToeBarLeafspringAxle, RearLateralDampingMatchesKrotLatB) {
    ExposedUAZSAEToeBarAxle axle;
    ChLinkRSDA dummy_link;

    auto latA = axle.getLatTorqueFunctorA();
    auto latB = axle.getLatTorqueFunctorB();
    ASSERT_NE(latA, nullptr);
    ASSERT_NE(latB, nullptr);

    // For LinearSpringDamperTorque(k, c, 0): evaluate(0, 0, 1, 0, link) == -k,
    // and evaluate(0, 0, 0, 1, link) == -c.
    const double kA = -latA->evaluate(0.0, 0.0, 1.0, 0.0, dummy_link);
    const double cA = -latA->evaluate(0.0, 0.0, 0.0, 1.0, dummy_link);
    const double kB = -latB->evaluate(0.0, 0.0, 1.0, 0.0, dummy_link);
    const double cB = -latB->evaluate(0.0, 0.0, 0.0, 1.0, dummy_link);

    ASSERT_GT(kA, 0.0);
    ASSERT_GT(kB, 0.0);
    ASSERT_NE(kA, kB);

    const double expected_damping_factor = 0.05;
    EXPECT_NEAR(cA / kA, expected_damping_factor, 1e-12);
    EXPECT_NEAR(cB / kB, expected_damping_factor, 1e-12);
    EXPECT_NEAR(cB, kB * expected_damping_factor, 1e-9);
}
