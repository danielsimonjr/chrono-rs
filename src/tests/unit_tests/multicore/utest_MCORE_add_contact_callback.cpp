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
//
// Unit tests verifying that AddContactCallback receives true world-space vpA
// and vpB (matching ReportAllContacts) for translated bodies in both
// ChSystemMulticoreNSC and ChSystemMulticoreSMC (#1015).
//
// =============================================================================

#include <gtest/gtest.h>

#include "chrono/physics/ChBodyEasy.h"
#include "chrono_multicore/collision/ChContactContainerMulticoreNSC.h"
#include "chrono_multicore/physics/ChSystemMulticore.h"

using namespace chrono;

namespace {

class CaptureAddContact : public ChContactContainer::AddContactCallback {
  public:
    int count = 0;
    ChVector3d vpA{0, 0, 0};
    ChVector3d vpB{0, 0, 0};

    void OnAddContact(const ChCollisionInfo& contactinfo, ChContactMaterialComposite* const material) override {
        count++;
        vpA = contactinfo.vpA;
        vpB = contactinfo.vpB;
    }
};

class CaptureReportContact : public ChContactContainer::ReportContactCallback {
  public:
    int count = 0;
    ChVector3d pA{0, 0, 0};
    ChVector3d pB{0, 0, 0};

    bool OnReportContact(const ChVector3d& ptA,
                         const ChVector3d& ptB,
                         const ChMatrix33<>& plane_coord,
                         double distance,
                         double eff_radius,
                         const ChVector3d& react_forces,
                         const ChVector3d& react_torques,
                         ChContactable* modA,
                         ChContactable* modB,
                         int constraint_offset) override {
        count++;
        pA = ptA;
        pB = ptB;
        return true;
    }
};

class AssemblyContactContainer : public ChContactContainerMulticoreNSC {
  public:
    using ChContactContainerMulticoreNSC::ChContactContainerMulticoreNSC;
    using ChContactContainerMulticoreNSC::AddContact;

    void AddContact(const ChCollisionInfo&) override {
        ADD_FAILURE() << "Assembly must not reinsert a contact reported by collision detection";
    }
};

template <typename SystemT, typename MaterialT, bool assemble = false>
void VerifyTranslatedContactPoints() {
    SystemT sys;
    sys.SetCollisionSystemType(ChCollisionSystem::Type::MULTICORE);
    sys.SetNumThreads(1);
    sys.SetGravitationalAcceleration(ChVector3d(0, 0, 0));

    auto mat = chrono_types::make_shared<MaterialT>();

    const ChVector3d posA(10.0, 20.0, 30.0);
    const ChVector3d posB(10.0, 20.0, 30.98);
    const double radius = 0.5;

    auto bodyA = chrono_types::make_shared<ChBodyEasySphere>(radius, 1000.0, false, true, mat);
    bodyA->SetPos(posA);
    bodyA->SetFixed(true);
    sys.AddBody(bodyA);

    auto bodyB = chrono_types::make_shared<ChBodyEasySphere>(radius, 1000.0, false, true, mat);
    bodyB->SetPos(posB);
    sys.AddBody(bodyB);

    if constexpr (assemble) {
        sys.SetContactContainer(chrono_types::make_shared<AssemblyContactContainer>(sys.data_manager));
        sys.GetCollisionSystem()->Initialize();
        sys.Initialize();
        ASSERT_EQ(sys.GetContactContainer()->GetNumContacts(), 1);
    }

    auto add_cb = chrono_types::make_shared<CaptureAddContact>();
    sys.GetContactContainer()->RegisterAddContactCallback(add_cb);

    if constexpr (assemble) {
        sys.AssembleSystem();
        EXPECT_EQ(sys.GetContactContainer()->GetNumContacts(), 1);
    } else {
        sys.DoStepDynamics(1e-4);
    }

    ASSERT_EQ(add_cb->count, 1);
    if constexpr (!assemble) {
        auto report_cb = chrono_types::make_shared<CaptureReportContact>();
        sys.GetContactContainer()->ReportAllContacts(report_cb);
        ASSERT_EQ(report_cb->count, 1);

        EXPECT_NEAR(add_cb->vpA.x(), report_cb->pA.x(), 1e-6);
        EXPECT_NEAR(add_cb->vpA.y(), report_cb->pA.y(), 1e-6);
        EXPECT_NEAR(add_cb->vpA.z(), report_cb->pA.z(), 1e-6);

        EXPECT_NEAR(add_cb->vpB.x(), report_cb->pB.x(), 1e-6);
        EXPECT_NEAR(add_cb->vpB.y(), report_cb->pB.y(), 1e-6);
        EXPECT_NEAR(add_cb->vpB.z(), report_cb->pB.z(), 1e-6);
    }

    EXPECT_NEAR(add_cb->vpA.x(), 10.0, 1e-3);
    EXPECT_NEAR(add_cb->vpA.y(), 20.0, 1e-3);
    EXPECT_NEAR(add_cb->vpA.z(), 30.5, 0.05);
    EXPECT_NEAR(add_cb->vpB.x(), posB.x(), 1e-3);
    EXPECT_NEAR(add_cb->vpB.y(), posB.y(), 1e-3);
    EXPECT_NEAR(add_cb->vpB.z(), posB.z() - radius, 0.05);
}

}  // namespace

TEST(MulticoreAddContactCallback, WorldSpacePointsNSC) {
    VerifyTranslatedContactPoints<ChSystemMulticoreNSC, ChContactMaterialNSC>();
}

TEST(MulticoreAddContactCallback, AssemblyUsesReportedWorldSpacePoints) {
    VerifyTranslatedContactPoints<ChSystemMulticoreNSC, ChContactMaterialNSC, true>();
}

TEST(MulticoreAddContactCallback, WorldSpacePointsSMC) {
    VerifyTranslatedContactPoints<ChSystemMulticoreSMC, ChContactMaterialSMC>();
}
