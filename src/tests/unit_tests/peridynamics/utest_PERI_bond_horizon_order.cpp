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

#include "chrono_peridynamics/ChPeridynamics.h"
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

}  // namespace
