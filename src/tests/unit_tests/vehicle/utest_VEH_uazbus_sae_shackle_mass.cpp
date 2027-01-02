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

#include "chrono_models/vehicle/uaz/UAZBUS_SAELeafspringAxle.h"
#include "chrono_models/vehicle/uaz/UAZBUS_SAEToeBarLeafspringAxle.h"

using namespace chrono;
using namespace chrono::vehicle;
using namespace chrono::vehicle::uaz;

namespace {

class RearProbe : public UAZBUS_SAELeafspringAxle {
  public:
    RearProbe() : UAZBUS_SAELeafspringAxle("rear") {}
    double ShackleMass() const { return getShackleMass(); }
    double ClampMass() const { return getClampMass(); }
};

class FrontProbe : public UAZBUS_SAEToeBarLeafspringAxle {
  public:
    FrontProbe() : UAZBUS_SAEToeBarLeafspringAxle("front") {}
    double ShackleMass() const { return getShackleMass(); }
    double ClampMass() const { return getClampMass(); }
};

}  // namespace

TEST(UAZBUSSAEAxleTest, ShackleMassGettersReturnConfiguredValues) {
    RearProbe rear;
    EXPECT_DOUBLE_EQ(rear.ShackleMass(), 0.77715);
    EXPECT_DOUBLE_EQ(rear.ClampMass(), 0.77715);

    FrontProbe front;
    EXPECT_DOUBLE_EQ(front.ShackleMass(), 0.70336);
    EXPECT_DOUBLE_EQ(front.ClampMass(), 0.70336);
}
