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

#include <cstring>

#include "gtest/gtest.h"

#include "chrono_sensor/sensors/ChNoiseModel.h"

using namespace chrono;
using namespace chrono::sensor;

TEST(NoiseRandomWalksTest, DefaultAndCustomConstructorsStartAtZeroError) {
    // Construct in non-zeroed storage to ensure both constructors explicitly zero random-walk state.
    alignas(ChNoiseRandomWalks) unsigned char buf4[sizeof(ChNoiseRandomWalks)];
    std::memset(buf4, 0x5A, sizeof(buf4));
    auto* rw4 = new (buf4) ChNoiseRandomWalks(0.0f, 0.0f, 10.0f, ChVector3d(0, 0, 0));

    ChVector3d data4(1.0, 2.0, 3.0);
    rw4->AddNoise(data4, 0.0f, 0.5f);
    EXPECT_DOUBLE_EQ(data4.x(), 1.0);
    EXPECT_DOUBLE_EQ(data4.y(), 2.0);
    EXPECT_DOUBLE_EQ(data4.z(), 3.0);
    rw4->~ChNoiseRandomWalks();

    alignas(ChNoiseRandomWalks) unsigned char buf6[sizeof(ChNoiseRandomWalks)];
    std::memset(buf6, 0x5A, sizeof(buf6));
    auto* rw6 = new (buf6) ChNoiseRandomWalks(0.0f, 0.0f, 10.0f, 0.03, 0.005, ChVector3d(0, 0, 0));

    ChVector3d data6(1.0, 2.0, 3.0);
    rw6->AddNoise(data6, 0.0f, 0.5f);
    EXPECT_DOUBLE_EQ(data6.x(), 1.0);
    EXPECT_DOUBLE_EQ(data6.y(), 2.0);
    EXPECT_DOUBLE_EQ(data6.z(), 3.0);
    rw6->~ChNoiseRandomWalks();
}
