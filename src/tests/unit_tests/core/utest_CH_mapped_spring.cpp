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

#include "chrono/input_output/ChUtilsJSON.h"
#include "chrono/utils/ChForceFunctors.h"

using namespace chrono;

namespace {

TEST(MappedSpring, JsonLimitsAffectTheAppliedForce) {
    rapidjson::Document doc;
    doc.Parse(R"({"Preload":7,"Deformation":[0,1],"Map Data":[[-1,0,0],[1,0,0]],"Minimum Length":0.4,"Maximum Length":0.6})");
    ASSERT_FALSE(doc.HasParseError());
    double rest = -1;
    auto law = ReadTSDAFunctorJSON(doc, rest);
    ASSERT_TRUE(law);
    ASSERT_EQ(rest, 0);
    ChLinkTSDA link;
    EXPECT_NEAR(law->evaluate(0, rest, 0.39, 0, link), 1007, 1e-10);
    for (double length : {0.4, 0.5, 0.6})
        EXPECT_DOUBLE_EQ(law->evaluate(0, rest, length, 0, link), 7);
    EXPECT_NEAR(law->evaluate(0, rest, 0.61, 0, link), -993, 1e-10);
}

TEST(MappedSpring, CustomStopsUseAbsoluteLengthAndAddOnce) {
    ChLinkTSDA link;
    utils::MapSpringDamperForce map(7);
    // F = 8 * deformation + 2 * velocity, including in extrapolation.
    map.set_deformations({-0.125, 0.125});
    map.add_pointC(-1, {-3, -1});
    map.add_pointC(1, {1, 3});
    for (bool stopped : {false, true}) {
        if (stopped) {
            map.enable_stops(0.375, 0.625);
            map.set_stops({{0, 0}, {0.25, 60}}, {{0, 0}, {0.25, 100}});
        }
        for (double length : {0.25, 0.375, 0.5, 0.625, 0.75}) {
            const double stop = !stopped ? 0 : length < 0.375 ? 30 : length > 0.625 ? -50 : 0;
            EXPECT_DOUBLE_EQ(map.evaluate_stops(length), stop);
            for (double velocity : {-2.0, -0.5, 0.0, 0.5, 2.0}) {
                const double base = 7 - 8 * (length - 0.5) - 2 * velocity;
                EXPECT_DOUBLE_EQ(map.evaluate(0, 0.5, length, velocity, link), base + stop);
            }
        }
    }
}

}  // namespace
