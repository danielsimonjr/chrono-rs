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

#include <sstream>

#include "gtest/gtest.h"

#include "chrono/physics/ChContactContainerNSC.h"
#include "chrono/serialization/ChArchiveBinary.h"
#include "chrono/serialization/ChArchiveJSON.h"
#include "chrono/solver/ChSolverPSOR.h"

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

ChContactContainerNSC& Container(ChSystemNSC& sys) {
    return static_cast<ChContactContainerNSC&>(*sys.GetContactContainer());
}

template <class Out, class In, class T>
void RoundTrip(T& source, T& dest) {
    std::stringstream buffer;
    {
        Out archive(buffer);
        archive << CHNVP(source, "value");
    }
    In archive(buffer);
    archive >> CHNVP(dest, "value");
}

TEST(ContactState, MinimumBounceSpeed) {
    ChSystemNSC sys;
    EXPECT_DOUBLE_EQ(Container(sys).GetMinBounceSpeed(), 0.15);
    sys.SetMinBounceSpeed(0.375);
    Container(sys).RemoveAllContacts();
    ChContactContainerNSC container(Container(sys));
    EXPECT_DOUBLE_EQ(container.GetMinBounceSpeed(), 0.375);
    EXPECT_EQ(container.GetSystem(), nullptr);
    ChSystemNSC copy(sys);
    EXPECT_DOUBLE_EQ(Container(copy).GetMinBounceSpeed(), 0.375);
    EXPECT_EQ(Container(copy).GetSystem(), &copy);
    EXPECT_EQ(Container(copy).GetNumContacts(), 0u);
    sys.SetContactContainer(chrono_types::make_shared<ChContactContainerNSC>());
    EXPECT_DOUBLE_EQ(Container(sys).GetMinBounceSpeed(), 0.15);
    EXPECT_DOUBLE_EQ(Container(copy).GetMinBounceSpeed(), 0.375);
    sys.SetContactContainer(chrono_types::make_shared<ChContactContainerNSC>(container));
    EXPECT_DOUBLE_EQ(Container(sys).GetMinBounceSpeed(), 0.375);

    ChContactContainerNSC restored;
    RoundTrip<ChArchiveOutBinary, ChArchiveInBinary>(container, restored);
    EXPECT_DOUBLE_EQ(restored.GetMinBounceSpeed(), 0.375);
    ChSystemNSC binary;
    RoundTrip<ChArchiveOutBinary, ChArchiveInBinary>(sys, binary);
    EXPECT_DOUBLE_EQ(Container(binary).GetMinBounceSpeed(), 0.375);
    ChSystemNSC json;
    RoundTrip<ChArchiveOutJSON, ChArchiveInJSON>(sys, json);
    EXPECT_DOUBLE_EQ(Container(json).GetMinBounceSpeed(), 0.375);
}

ChCollisionInfo Contact(ChBody& a, ChBody& b, double depth = 1e-4) {
    if (!a.GetCollisionModel())
        a.AddCollisionModel(chrono_types::make_shared<ChCollisionModel>());
    if (!b.GetCollisionModel())
        b.AddCollisionModel(chrono_types::make_shared<ChCollisionModel>());
    ChCollisionInfo info;
    info.modelA = a.GetCollisionModel().get();
    info.modelB = b.GetCollisionModel().get();
    info.vN = VECT_X;
    info.vpA = VECT_X;
    info.vpB = (1 - depth) * VECT_X;
    info.distance = -depth;
    info.eff_radius = 0.5;
    return info;
}

// Solve one normal impact on a fixed wall with unit moving mass. The wall is A.
// With friction zero this also exercises rolling-contact slot reuse without tangential slip.
double Impact(ChSystemNSC& sys, ChBody& wall, ChBody& ball, double speed, bool rolling, double compliance = 0.) {
    auto material = chrono_types::make_shared<ChContactMaterialNSC>();
    material->SetFriction(0);
    material->SetRollingFriction(rolling ? 0.01f : 0);
    material->SetRestitution(1);
    material->SetCompliance(float(compliance / 2));
    ball.SetPosDt(-speed * VECT_X);
    auto& container = Container(sys);
    container.BeginAddContact();
    container.AddContact(Contact(wall, ball), material, material);
    container.EndAddContact();
    EXPECT_EQ(container.GetNumConstraintsUnilateral(), rolling ? 6u : 3u);

    ChSystemDescriptor descriptor;
    descriptor.BeginInsertion();
    wall.InjectVariables(descriptor);
    ball.InjectVariables(descriptor);
    container.InjectConstraints(descriptor);
    descriptor.EndInsertion();
    container.ConstraintsBiReset();
    container.ConstraintsBiLoad_C(100.);
    ball.Variables().Force().setZero();
    ball.Variables().Force()(0) = -speed;
    ChSolverPSOR solver;
    solver.SetMaxIterations(100);
    solver.SetTolerance(1e-12);
    solver.Solve(descriptor);
    return ball.Variables().State()(0);
}

TEST(ContactState, BounceDecisionsOnCreationAndReuse) {
    ChSystemNSC defaults;
    ChSystemNSC control;
    control.SetMinBounceSpeed(0.15);
    ChBody wall, ball;
    wall.SetFixed(true);
    ball.SetMass(1);
    for (bool rolling : {false, true}) {
        for (double speed : {0.05, 1., 0.05}) {
            double expected = speed > 0.15 ? speed : 0.01;
            EXPECT_NEAR(Impact(defaults, wall, ball, speed, rolling), expected, 1e-9);
            EXPECT_NEAR(Impact(control, wall, ball, speed, rolling), expected, 1e-9);
        }
    }
    control.SetMinBounceSpeed(0.02);
    ChSystemNSC copy(control);
    EXPECT_EQ(Container(copy).GetNumContacts(), 0u);
    EXPECT_NEAR(Impact(copy, wall, ball, 0.05, true), 0.05, 1e-9);
}

}  // namespace
