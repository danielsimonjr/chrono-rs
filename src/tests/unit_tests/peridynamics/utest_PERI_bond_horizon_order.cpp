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

#include <cmath>
#include <utility>

#include "gtest/gtest.h"

#include "chrono_peridynamics/ChPeridynamics.h"
#include "chrono_peridynamics/ChMatterPeriLinearElastic.h"
#include "chrono_peridynamics/ChMatterPeriLiquid.h"
#include "chrono_peridynamics/ChMatterPeriSprings.h"

using namespace chrono;
using namespace chrono::peridynamics;

namespace {

TEST(PeridynamicsMatter, AddProximityIsIndependentOfNodePointerOrder) {
    auto a = chrono_types::make_shared<ChNodePeri>();
    auto b = chrono_types::make_shared<ChNodePeri>();
    a->SetPos(ChVector3d(0.0, 0.0, 0.0));
    b->SetPos(ChVector3d(0.35, 0.0, 0.0));

    // Order pointers deterministically so lo < hi in memory.
    auto lo = (a.get() < b.get()) ? a : b;
    auto hi = (a.get() < b.get()) ? b : a;

    // Mean horizon is 0.5 * (0.2 + 0.6) = 0.40, which exceeds distance 0.35.
    // Case 1: smaller horizon on lower address, larger horizon on higher address.
    lo->h_rad = 0.2;
    hi->h_rad = 0.6;
    ChMatterPeriSprings matter1;
    matter1.AddNode(lo);
    matter1.AddNode(hi);
    const bool added1 = matter1.AddProximity(lo.get(), hi.get());

    // Case 2: swap which node carries which horizon while keeping geometry identical.
    lo->h_rad = 0.6;
    hi->h_rad = 0.2;
    ChMatterPeriSprings matter2;
    matter2.AddNode(lo);
    matter2.AddNode(hi);
    const bool added2 = matter2.AddProximity(lo.get(), hi.get());

    EXPECT_EQ(added1, added2);
    EXPECT_TRUE(added1);
    EXPECT_EQ(matter1.GetNbonds(), 1u);
    EXPECT_EQ(matter2.GetNbonds(), 1u);

    // Distance 0.45 exceeds mean horizon 0.40 -> rejected regardless of pointer order.
    hi->SetPos(ChVector3d(0.45, 0.0, 0.0));
    lo->SetPos(ChVector3d(0.0, 0.0, 0.0));
    ChMatterPeriSprings matter3;
    matter3.AddNode(lo);
    matter3.AddNode(hi);
    EXPECT_FALSE(matter3.AddProximity(lo.get(), hi.get()));
    EXPECT_EQ(matter3.GetNbonds(), 0u);
}

// Forces on the node at x = 0 and on the node at x = 0.35 + stretch, bonded at distance 0.35.
// The horizons are 0.2 and 0.6, so the bond is longer than the smaller horizon and shorter than their mean.
std::pair<ChVector3d, ChVector3d> BondForces(ChMatterPeriBase& matter, bool small_horizon_first, double stretch) {
    auto a = chrono_types::make_shared<ChNodePeri>();
    auto b = chrono_types::make_shared<ChNodePeri>();
    auto lo = (a.get() < b.get()) ? a : b;
    auto hi = (a.get() < b.get()) ? b : a;
    lo->h_rad = small_horizon_first ? 0.2 : 0.6;
    hi->h_rad = small_horizon_first ? 0.6 : 0.2;
    for (auto& node : {lo, hi}) {
        node->SetMass(2.0);
        node->volume = 0.1;
        node->F_peridyn = VNULL;
    }
    lo->SetX0(ChVector3d(0.0, 0.0, 0.0));
    lo->SetPos(ChVector3d(0.0, 0.0, 0.0));
    hi->SetX0(ChVector3d(0.35, 0.0, 0.0));
    hi->SetPos(ChVector3d(0.35, 0.0, 0.0));

    matter.AddNode(lo);
    matter.AddNode(hi);
    EXPECT_TRUE(matter.AddProximity(lo.get(), hi.get()));
    hi->SetPos(ChVector3d(0.35 + stretch, 0.0, 0.0));
    matter.ComputeForces();
    return {lo->F_peridyn, hi->F_peridyn};
}

TEST(PeridynamicsMatter, LinearElasticForceIsIndependentOfNodePointerOrder) {
    const double stretch = 0.01;
    const double bulk = 1000.0;
    // With one bond the extension is purely volumetric: theta = 3 e / d, and the influence function cancels,
    // so each node gets 9 K e V / d^2.
    const double expected = 9.0 * bulk * stretch * 0.1 / (0.35 * 0.35);

    for (bool small_horizon_first : {true, false}) {
        ChMatterPeriLinearElastic matter;
        matter.k_bulk = bulk;
        matter.G = 600.0;
        const auto force = BondForces(matter, small_horizon_first, stretch);
        ASSERT_TRUE(std::isfinite(force.first.x())) << "small horizon first: " << small_horizon_first;
        ASSERT_TRUE(std::isfinite(force.second.x())) << "small horizon first: " << small_horizon_first;
        EXPECT_NEAR(force.first.x(), expected, 1e-9 * expected);
        EXPECT_NEAR(force.second.x(), -expected, 1e-9 * expected);
        EXPECT_EQ(force.first.y(), 0.0);
        EXPECT_EQ(force.first.z(), 0.0);
    }
}

TEST(PeridynamicsMatter, LiquidForceIsIndependentOfNodePointerOrder) {
    ChMatterPeriLiquid matter1;
    ChMatterPeriLiquid matter2;
    const auto force1 = BondForces(matter1, true, 0.0);
    const auto force2 = BondForces(matter2, false, 0.0);

    // The bond is inside the mean horizon 0.4, so the kernels are not zero.
    ASSERT_TRUE(std::isfinite(force1.first.x()));
    EXPECT_GT(std::abs(force1.first.x()), 0.0);
    EXPECT_DOUBLE_EQ(force1.first.x(), force2.first.x());
    EXPECT_DOUBLE_EQ(force1.second.x(), force2.second.x());
    EXPECT_DOUBLE_EQ(force1.first.x(), -force1.second.x());
}

}  // namespace
