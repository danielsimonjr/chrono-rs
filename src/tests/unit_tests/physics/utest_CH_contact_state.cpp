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

#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChSystemSMC.h"

using namespace chrono;

namespace {

void CheckSleepCounters(ChSystem& sys) {
    sys.SetSleepingAllowed(true);
    auto body = chrono_types::make_shared<ChBody>();
    auto shaft = chrono_types::make_shared<ChShaft>();
    auto check = [&](unsigned int active, unsigned int sleeping, unsigned int fixed, unsigned int sleeping_bodies) {
        sys.Setup();
        EXPECT_EQ(sys.GetNumShafts(), active);
        EXPECT_EQ(sys.GetNumShaftsSleeping(), sleeping);
        EXPECT_EQ(sys.GetNumShaftsFixed(), fixed);
        EXPECT_EQ(sys.GetNumShaftsTotal(), active + sleeping + fixed);
        EXPECT_EQ(sys.GetNumBodiesSleeping(), sleeping_bodies);
    };

    sys.AddShaft(shaft);
    shaft->SetSleeping(true);
    check(0, 1, 0, 0);
    sys.RemoveShaft(shaft);
    sys.AddBody(body);
    body->SetSleeping(true);
    check(0, 0, 0, 1);

    auto second = chrono_types::make_shared<ChShaft>();
    auto fixed = chrono_types::make_shared<ChShaft>();
    sys.AddShaft(shaft);
    sys.AddShaft(second);
    sys.AddShaft(fixed);
    second->SetSleeping(true);
    fixed->SetFixed(true);
    fixed->SetSleeping(true);
    check(0, 2, 1, 1);
    shaft->SetSleeping(false);
    check(1, 1, 1, 1);
    second->SetSleeping(false);
    check(2, 0, 1, 1);
}

TEST(ContactState, IndependentSleepCounters) {
    ChSystemNSC nsc;
    ChSystemSMC smc;
    CheckSleepCounters(nsc);
    CheckSleepCounters(smc);
}

}  // namespace
