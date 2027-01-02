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

#include <new>

#include "chrono/collision/bullet/ChCollisionSystemBullet.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono_peridynamics/ChPeridynamics.h"
#include "chrono_peridynamics/ChMatterPeriBB.h"

using namespace chrono;
using namespace chrono::peridynamics;

TEST(PeridynamicsContactTest, IntactBondSuppressesSelfContact) {
    ChSystemNSC sys;
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    sys.SetGravitationalAcceleration(VNULL);

    auto peri = chrono_types::make_shared<ChPeridynamics>();
    auto matter = chrono_types::make_shared<ChMatterPeriBB>();
    peri->AddMatter(matter);
    sys.Add(peri);

    auto make_node = [&](const ChVector3d& pos, bool req_bonds) {
        auto node = chrono_types::make_shared<ChNodePeri>();
        node->SetX0(pos);
        node->SetPos(pos);
        node->SetMass(1.0);
        node->volume = 1e-3;
        node->vol_size = 0.1;
        node->h_rad = 0.12;
        node->coll_rad = 0.05;
        node->is_boundary = true;
        node->is_requiring_bonds = req_bonds;
        peri->AddNode(node);
        matter->AddNode(node);
        return node;
    };

    // Two boundary nodes separated by 0.08 m with collision radius 0.05 m (overlapping spheres)
    // and horizon 0.2 m (so they form an intact bond).
    auto nodeA = make_node(ChVector3d(0.0, 0.0, 0.0), true);
    auto nodeB = make_node(ChVector3d(0.08, 0.0, 0.0), true);

    ChPeridynamics::SetupInitialBonds(&sys, peri);
    ASSERT_EQ(matter->GetNbonds(), 1u);

    // Intact bond must suppress self-contact between nodeA and nodeB.
    sys.ComputeCollisions();
    EXPECT_EQ(sys.GetNumContacts(), 0u);

    // An unbonded third boundary node overlapping nodeB must still generate contact.
    auto nodeC = make_node(ChVector3d(0.16, 0.0, 0.0), false);
    sys.Setup();
    sys.Update(UpdateFlags::UPDATE_ALL);
    sys.ComputeCollisions();
    EXPECT_EQ(sys.GetNumContacts(), 1u);

    // Once the bond between nodeA and nodeB breaks, contact between them must be allowed again.
    for (auto& kv : matter->GetMapOfBonds()) {
        kv.second.broken = true;
    }
    sys.ComputeCollisions();
    EXPECT_EQ(sys.GetNumContacts(), 2u);
}

// A destroyed container leaves its filter in the callback chain. A new container at the same address must still get
// its own filter, which replaces the old one.
TEST(PeridynamicsContactTest, ContainerAtReusedAddressSuppressesSelfContact) {
    ChSystemNSC sys;
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    sys.SetGravitationalAcceleration(VNULL);

    alignas(ChPeridynamics) unsigned char storage[sizeof(ChPeridynamics)];

    std::weak_ptr<ChCollisionSystem::BroadphaseCallback> previous;

    for (int pass = 0; pass < 3; ++pass) {
        std::shared_ptr<ChPeridynamics> peri(::new (static_cast<void*>(storage)) ChPeridynamics(),
                                             [](ChPeridynamics* p) { p->~ChPeridynamics(); });
        auto matter = chrono_types::make_shared<ChMatterPeriBB>();
        peri->AddMatter(matter);
        for (double x : {0.0, 0.08}) {
            auto node = chrono_types::make_shared<ChNodePeri>();
            node->SetX0(ChVector3d(x, 0.0, 0.0));
            node->SetPos(ChVector3d(x, 0.0, 0.0));
            node->SetMass(1.0);
            node->volume = 1e-3;
            node->vol_size = 0.1;
            node->h_rad = 0.12;
            node->coll_rad = 0.05;
            node->is_boundary = true;
            node->is_requiring_bonds = true;
            peri->AddNode(node);
            matter->AddNode(node);
        }
        sys.Add(peri);

        ChPeridynamics::SetupInitialBonds(&sys, peri);
        ASSERT_EQ(matter->GetNbonds(), 1u) << "pass " << pass;
        sys.ComputeCollisions();
        EXPECT_EQ(sys.GetNumContacts(), 0u) << "pass " << pass;

        // The filter of the destroyed container is released.
        EXPECT_TRUE(previous.expired()) << "pass " << pass;
        previous = sys.GetCollisionSystem()->GetBroadphaseCallback();
        EXPECT_FALSE(previous.expired()) << "pass " << pass;

        sys.Remove(peri);
        ASSERT_EQ(peri.use_count(), 1) << "pass " << pass;
    }
}
