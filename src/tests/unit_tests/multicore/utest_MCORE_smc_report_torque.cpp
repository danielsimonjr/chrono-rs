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
// Unit tests for ChContactContainerMulticore::ReportAllContacts SMC contact
// torque calculation (#1026):
//   When rolling and spinning friction are zero, the contact torque at the
//   contact point must vanish even when body B moves and rotates during the
//   step (both for plain ChBody and for ChBodyAuxRef with an offset COM).
//
// =============================================================================

#include <gtest/gtest.h>

#include "chrono/physics/ChBodyAuxRef.h"
#include "chrono/physics/ChBodyEasy.h"
#include "chrono_multicore/physics/ChSystemMulticore.h"

using namespace chrono;

namespace {

class CaptureReportTorque : public ChContactContainer::ReportContactCallback {
  public:
    struct Entry {
        ChVector3d force;
        ChVector3d torque;
    };
    std::vector<Entry> entries;

    bool OnReportContact(const ChVector3d& pA,
                         const ChVector3d& pB,
                         const ChMatrix33<>& plane_coord,
                         double distance,
                         double eff_radius,
                         const ChVector3d& react_forces,
                         const ChVector3d& react_torques,
                         ChContactable* modA,
                         ChContactable* modB,
                         int constraint_offset) override {
        entries.push_back({react_forces, react_torques});
        return true;
    }
};

}  // namespace

TEST(MulticoreSMCReportTorque, ZeroContactTorqueWithoutRollingSpinningFriction) {
    ChSystemMulticoreSMC sys;
    sys.SetCollisionSystemType(ChCollisionSystem::Type::MULTICORE);
    sys.SetNumThreads(1);
    sys.SetGravitationalAcceleration(ChVector3d(0, 0, -9.81));
    sys.GetSettings()->solver.contact_force_model = ChSystemSMC::Hooke;
    sys.GetSettings()->solver.tangential_displ_mode = ChSystemSMC::OneStep;
    sys.GetSettings()->solver.use_material_properties = false;

    auto mat = chrono_types::make_shared<ChContactMaterialSMC>();
    mat->SetFriction(0.4f);
    mat->SetRollingFriction(0.0f);
    mat->SetSpinningFriction(0.0f);
    mat->SetRestitution(0.0f);
    mat->SetAdhesion(0.0f);
    mat->SetKn(2e5f);
    mat->SetKt(2e5f);
    mat->SetGn(40.0f);
    mat->SetGt(20.0f);

    // Fixed ground slab with top face at z = 0.0
    auto ground = chrono_types::make_shared<ChBodyEasyBox>(4.0, 4.0, 0.2, 1000.0, false, true, mat);
    ground->SetPos(ChVector3d(0, 0, -0.1));
    ground->SetFixed(true);
    sys.AddBody(ground);

    // Moving and spinning plain ChBody sphere penetrating the floor by 0.2 mm
    const double radius = 0.1;
    auto ball = chrono_types::make_shared<ChBodyEasySphere>(radius, 1000.0, false, true, mat);
    ball->SetMass(0.5);
    ball->SetInertiaXX(ChVector3d(0.002, 0.002, 0.002));
    ball->SetPos(ChVector3d(0.0, 0.0, radius - 0.0002));
    ball->SetLinVel(ChVector3d(0.5, 0.2, 0.0));
    ball->SetAngVelLocal(ChVector3d(1.0, -2.0, 3.0));
    sys.AddBody(ball);

    // Moving and spinning ChBodyAuxRef sphere with a non-zero COM-to-REF offset
    auto aux = chrono_types::make_shared<ChBodyAuxRef>();
    aux->SetMass(0.5);
    aux->SetInertiaXX(ChVector3d(0.002, 0.002, 0.002));
    aux->SetFrameCOMToRef(ChFramed(ChVector3d(0.25, -0.15, 0.05), QUNIT));
    aux->SetFrameCOMToAbs(ChFramed(ChVector3d(0.6, 0.0, radius - 0.0002), QUNIT));
    aux->SetLinVel(ChVector3d(0.5, -0.3, 0.0));
    aux->SetAngVelLocal(ChVector3d(-1.5, 2.0, 1.0));
    auto sphere_shape = chrono_types::make_shared<ChCollisionShapeSphere>(mat, radius);
    // Collision shape is placed in REF frame, so center at COM-to-REF offset puts the sphere at COM
    aux->AddCollisionShape(sphere_shape, ChFramed(ChVector3d(0.25, -0.15, 0.05), QUNIT));
    aux->EnableCollision(true);
    sys.AddBody(aux);

    sys.DoStepDynamics(1e-3);

    auto cb = chrono_types::make_shared<CaptureReportTorque>();
    sys.GetContactContainer()->ReportAllContacts(cb);
    ASSERT_EQ(cb->entries.size(), 2u);

    for (const auto& entry : cb->entries) {
        const double f_mag = entry.force.Length();
        ASSERT_GT(f_mag, 1.0);
        // With zero rolling and spinning friction, contact-point torque must be zero.
        EXPECT_LT(entry.torque.Length(), 1e-12 * f_mag * radius)
            << "Reported spurious contact torque: " << entry.torque << " for force " << entry.force;
    }
}
