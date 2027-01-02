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

#include "chrono_models/vehicle/mtv/powertrain/FMTV_AutomaticTransmissionShafts.h"
#include "chrono_vehicle/powertrain/AutomaticTransmissionShafts.h"

using namespace chrono;
using namespace chrono::vehicle;
using namespace chrono::vehicle::fmtv;

TEST(FMTVTransmissionTest, CapacityFactorMapMatchesJSON) {
    FMTV_AutomaticTransmissionShafts model("fmtv_trans");
    auto model_map = chrono_types::make_shared<ChFunctionInterp>();
    model.SetTorqueConverterCapacityFactorMap(model_map);

    AutomaticTransmissionShafts json_trans(std::string(CH_VEH_DATA) +
                                           "mtv/powertrain/FMTV_AutomaticTransmissionShafts.json");
    auto json_map = chrono_types::make_shared<ChFunctionInterp>();
    json_trans.SetTorqueConverterCapacityFactorMap(json_map);

    const auto& pts = model_map->GetTable();
    ASSERT_FALSE(pts.empty());
    EXPECT_DOUBLE_EQ(pts.begin()->first, 0.0);
    EXPECT_DOUBLE_EQ(pts.rbegin()->first, 1.0);

    for (const auto& kv : pts) {
        EXPECT_GE(kv.first, 0.0);
        EXPECT_LE(kv.first, 1.0);
        EXPECT_GT(kv.second, 0.0);
    }

    for (int i = 0; i <= 10; ++i) {
        double sr = 0.1 * i;
        EXPECT_NEAR(model_map->GetVal(sr), json_map->GetVal(sr), 1e-12) << "at speed ratio " << sr;
    }
}
