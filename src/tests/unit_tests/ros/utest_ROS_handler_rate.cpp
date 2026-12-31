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

#include <limits>
#include <stdexcept>

#include "gtest/gtest.h"

#include "chrono_ros/ChROSHandler.h"

using namespace chrono::ros;

namespace {

class DummyROSHandler : public ChROSHandler {
  public:
    explicit DummyROSHandler(double update_rate) : ChROSHandler(update_rate) {}
    virtual bool Initialize(ChROSBridge&) override { return true; }
    virtual void Tick(double) override {}
};

}  // namespace

TEST(ROSHandlerRateTest, RejectsNonFiniteAndNegativeUpdateRates) {
    EXPECT_THROW(DummyROSHandler(-1.0), std::invalid_argument);
    EXPECT_THROW(DummyROSHandler(std::numeric_limits<double>::quiet_NaN()), std::invalid_argument);
    EXPECT_THROW(DummyROSHandler(std::numeric_limits<double>::infinity()), std::invalid_argument);
    EXPECT_THROW(DummyROSHandler(-std::numeric_limits<double>::infinity()), std::invalid_argument);

    EXPECT_NO_THROW(DummyROSHandler(0.0));
    EXPECT_NO_THROW(DummyROSHandler(10.0));
}
