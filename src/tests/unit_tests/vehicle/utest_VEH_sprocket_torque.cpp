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

#include <gtest/gtest.h>

#include <cmath>
#include <cstdio>
#include <fstream>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include "chrono/core/ChDataPath.h"
#include "chrono/physics/ChContactContainerNSC.h"
#include "chrono/physics/ChSystem.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/ChPowertrainAssembly.h"
#include "chrono_vehicle/terrain/RigidTerrain.h"
#include "chrono_vehicle/tracked_vehicle/ChTrackContactManager.h"
#include "chrono_vehicle/tracked_vehicle/test_rig/ChTrackTestRig.h"
#include "chrono_vehicle/tracked_vehicle/vehicle/TrackedVehicle.h"
#include "chrono_vehicle/utils/ChVehicleUtilsJSON.h"

using namespace chrono;
using namespace chrono::vehicle;

namespace {

struct ReportedContact {
    ChVector3d pA;
    ChVector3d pB;
    ChMatrix33<> plane;
    double distance;
    ChVector3d force;
    ChVector3d torque;
    ChContactable* modA;
    ChContactable* modB;
};

class ListContactContainer : public ChContactContainerNSC {
  public:
    std::vector<ReportedContact> contacts;

    void ReportAllContacts(std::shared_ptr<ReportContactCallback> callback) override {
        for (const auto& c : contacts) {
            if (!callback->OnReportContact(c.pA, c.pB, c.plane, c.distance, 0.01, c.force, c.torque, c.modA, c.modB, 0))
                break;
        }
    }
};

class IndependentSprocketTorqueReporter : public ChContactContainer::ReportContactCallback {
  public:
    IndependentSprocketTorqueReporter(ChBody* gear_L, ChBody* gear_R) : m_gear_L(gear_L), m_gear_R(gear_R) {}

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
        if (distance > 0.0 || react_forces.IsNull())
            return true;

        auto accumulate = [&](ChBody* gear, ChVector3d& sum, size_t& count_a, size_t& count_b) {
            if (!gear)
                return;
            if (modA == gear) {
                ChVector3d F = -(plane_coord * react_forces);
                ChVector3d T = -(plane_coord * react_torques);
                sum += (pA - gear->GetPos()).Cross(F) + T;
                ++count_a;
            }
            if (modB == gear) {
                ChVector3d F = plane_coord * react_forces;
                ChVector3d T = plane_coord * react_torques;
                sum += (pB - gear->GetPos()).Cross(F) + T;
                ++count_b;
            }
        };

        accumulate(m_gear_L, torque_L, count_L_a, count_L_b);
        accumulate(m_gear_R, torque_R, count_R_a, count_R_b);
        return true;
    }

    ChVector3d torque_L{0, 0, 0};
    ChVector3d torque_R{0, 0, 0};
    size_t count_L_a = 0;
    size_t count_L_b = 0;
    size_t count_R_a = 0;
    size_t count_R_b = 0;

  private:
    ChBody* m_gear_L;
    ChBody* m_gear_R;
};

void ExpectVecNear(const ChVector3d& got, const ChVector3d& expected, double tol) {
    EXPECT_NEAR(got.x(), expected.x(), tol);
    EXPECT_NEAR(got.y(), expected.y(), tol);
    EXPECT_NEAR(got.z(), expected.z(), tol);
}

void SetupDataPaths() {
    SetChronoDataPath(CH_TRACK_DATA);
    SetVehicleDataPath(std::string(CH_TRACK_DATA) + "vehicle/");
}

}  // namespace

TEST(SprocketResistiveTorque, InvariantToBodyOrderAndMixedContacts) {
    SetupDataPaths();
    TrackedVehicle vehicle(GetVehicleDataFile("M113/vehicle/M113_Vehicle_SinglePin.json"), ChContactMethod::NSC);
    vehicle.Initialize(ChCoordsys<>(ChVector3d(1.5, -0.7, 0.9), QuatFromAngleZ(0.4) * QuatFromAngleX(0.05)));

    auto container = chrono_types::make_shared<ListContactContainer>();
    vehicle.GetSystem()->SetContactContainer(container);

    const ChMatrix33<> plane1(QuatFromAngleZ(0.35) * QuatFromAngleY(-0.5) * QuatFromAngleX(0.25));
    const ChMatrix33<> plane2(QuatFromAngleX(-0.6) * QuatFromAngleZ(0.8) * QuatFromAngleY(0.15));

    const ChVector3d f1_plane(180.0, -45.0, 95.0);
    const ChVector3d t1_plane(7.5, -12.0, 4.25);
    const ChVector3d f2_plane(-110.0, 62.0, 140.0);
    const ChVector3d t2_plane(-3.5, 9.0, -6.75);

    const ChVector3d f1_world = plane1 * f1_plane;
    const ChVector3d t1_world = plane1 * t1_plane;
    const ChVector3d f2_world = plane2 * f2_plane;
    const ChVector3d t2_world = plane2 * t2_plane;

    for (VehicleSide side : {LEFT, RIGHT}) {
        SCOPED_TRACE(side == LEFT ? "LEFT" : "RIGHT");
        auto track = vehicle.GetTrackAssembly(side);
        ChBody* gear = track->GetSprocket()->GetGearBody().get();
        ChBody* shoe = track->GetTrackShoe(0)->GetShoeBody().get();
        const ChVector3d center = gear->GetPos();
        ASSERT_GT(center.Length(), 0.5);

        const ChVector3d p_gear_1 = center + ChVector3d(0.18, -0.11, 0.24);
        const ChVector3d p_shoe_1 = p_gear_1 + ChVector3d(-0.004, 0.007, -0.003);
        const ChVector3d p_gear_2 = center + ChVector3d(-0.21, 0.14, -0.17);
        const ChVector3d p_shoe_2 = p_gear_2 + ChVector3d(0.005, -0.002, 0.006);

        const ChVector3d arm1 = (p_gear_1 - center).Cross(f1_world);
        const ChVector3d arm2 = (p_gear_2 - center).Cross(f2_world);
        ASSERT_GT(arm1.Cross(t1_world).Length(), 1.0);
        ASSERT_GT(arm2.Cross(t2_world).Length(), 1.0);

        const ChVector3d expected1 = arm1 + t1_world;
        const ChVector3d expected2 = arm2 + t2_world;

        const int side_flag = (side == LEFT) ? TrackedCollisionFlag::SPROCKET_LEFT : TrackedCollisionFlag::SPROCKET_RIGHT;
        const VehicleSide other_side = (side == LEFT) ? RIGHT : LEFT;
        const auto other_flag = (side == LEFT) ? TrackedCollisionFlag::SPROCKET_RIGHT : TrackedCollisionFlag::SPROCKET_LEFT;

        ChTrackContactManager manager;
        manager.MonitorContacts(side_flag);

        // Gear as body B: react_forces and react_torques act directly on the gear.
        container->contacts = {
            {p_shoe_1, p_gear_1, plane1, -0.002, f1_plane, t1_plane, shoe, gear},
        };
        manager.Process(&vehicle);
        EXPECT_TRUE(manager.InContact(static_cast<TrackedCollisionFlag::Enum>(side_flag)));
        EXPECT_FALSE(manager.InContact(other_flag));
        ExpectVecNear(manager.GetSprocketResistiveTorque(side), expected1, 1e-11);
        ExpectVecNear(manager.GetSprocketResistiveTorque(other_side), VNULL, 1e-15);

        // Same physical contact with gear as body A: swap contactables, witnesses, and body-B reactions.
        container->contacts = {
            {p_gear_1, p_shoe_1, plane1, -0.002, -f1_plane, -t1_plane, gear, shoe},
        };
        manager.Process(&vehicle);
        ExpectVecNear(manager.GetSprocketResistiveTorque(side), expected1, 1e-11);

        // Mixed list (one contact with gear as A, one with gear as B) plus filtered contacts
        // (positive separation and zero force with nonzero torque) and an unmonitored side contact.
        ChBody* other_gear = vehicle.GetTrackAssembly(other_side)->GetSprocket()->GetGearBody().get();
        container->contacts = {
            {p_gear_1, p_shoe_1, plane1, -0.002, -f1_plane, -t1_plane, gear, shoe},
            {p_shoe_2, p_gear_2, plane2, -0.003, f2_plane, t2_plane, shoe, gear},
            {p_gear_1, p_shoe_1, plane1, +0.001, -f1_plane, -t1_plane, gear, shoe},
            {p_shoe_2, p_gear_2, plane2, -0.001, VNULL, t2_plane, shoe, gear},
            {other_gear->GetPos() + ChVector3d(0.1, 0, 0), p_shoe_1, plane1, -0.002, f1_plane, t1_plane, other_gear, shoe},
        };
        manager.Process(&vehicle);
        EXPECT_TRUE(manager.InContact(static_cast<TrackedCollisionFlag::Enum>(side_flag)));
        EXPECT_FALSE(manager.InContact(other_flag));
        ExpectVecNear(manager.GetSprocketResistiveTorque(side), expected1 + expected2, 1e-11);
        ExpectVecNear(manager.GetSprocketResistiveTorque(other_side), VNULL, 1e-15);
    }
}

TEST(SprocketResistiveTorque, TrackTestRigMatchesMixedBodyOrder) {
    SetupDataPaths();
    for (const std::string& file : {
             "M113/track_assembly/M113_TrackAssemblySinglePin_Left.json",
             "M113/track_assembly/M113_TrackAssemblySinglePin_Right.json",
         }) {
        SCOPED_TRACE(file);
        ChTrackTestRig rig(GetVehicleDataFile(file), true, ChContactMethod::NSC);
        auto container = chrono_types::make_shared<ListContactContainer>();
        rig.GetSystem()->SetContactContainer(container);

        auto track = rig.GetTrackAssembly();
        const VehicleSide side = track->GetVehicleSide();
        ChBody* gear = track->GetSprocket()->GetGearBody().get();
        ChBody* shoe = track->GetTrackShoe(0)->GetShoeBody().get();
        ChBody* chassis = rig.GetChassisBody().get();

        const ChMatrix33<> planeA(QuatFromAngleY(0.45) * QuatFromAngleZ(-0.3));
        const ChMatrix33<> planeB(QuatFromAngleX(0.5) * QuatFromAngleY(-0.2));
        const ChVector3d fA_plane(90.0, 25.0, -60.0);
        const ChVector3d tA_plane(-5.0, 8.0, 3.0);
        const ChVector3d fB_plane(-70.0, -15.0, 110.0);
        const ChVector3d tB_plane(4.0, -6.5, 2.5);

        const ChVector3d center = gear->GetPos();
        const ChVector3d pA = center + ChVector3d(0.15, 0.08, -0.19);
        const ChVector3d pB = center + ChVector3d(-0.12, -0.09, 0.21);

        // First contact has gear as body A (so force/torque on gear are -(planeA * fA_plane), -(planeA * tA_plane)).
        // Second contact has gear as body B (force/torque on gear are +(planeB * fB_plane), +(planeB * tB_plane)).
        const ChVector3d expected = (pA - center).Cross(-(planeA * fA_plane)) - (planeA * tA_plane) +
                                    (pB - center).Cross(planeB * fB_plane) + (planeB * tB_plane);

        container->contacts = {
            {pA, pA + ChVector3d(0.01, 0, 0), planeA, -0.002, fA_plane, tA_plane, gear, shoe},
            {pB - ChVector3d(0.01, 0, 0), pB, planeB, -0.001, fB_plane, tB_plane, shoe, gear},
            {chassis->GetPos(), pB, planeB, -0.001, fB_plane, tB_plane, chassis, shoe},
        };

        ChTrackContactManager manager;
        manager.MonitorContacts(TrackedCollisionFlag::ALL);
        manager.Process(&rig);

        const auto sprocket_flag =
            (side == LEFT) ? TrackedCollisionFlag::SPROCKET_LEFT : TrackedCollisionFlag::SPROCKET_RIGHT;
        EXPECT_FALSE(manager.InContact(TrackedCollisionFlag::CHASSIS));
        EXPECT_TRUE(manager.InContact(sprocket_flag));
        ExpectVecNear(manager.GetSprocketResistiveTorque(side), expected, 1e-11);
    }
}

TEST(SprocketResistiveTorque, RealM113SmcEngagementConfinedToReport) {
    SetupDataPaths();

    auto make_vehicle = [](std::unique_ptr<TrackedVehicle>& vehicle, std::unique_ptr<RigidTerrain>& terrain) {
        vehicle = std::make_unique<TrackedVehicle>(GetVehicleDataFile("M113/vehicle/M113_Vehicle_SinglePin.json"),
                                                   ChContactMethod::SMC);
        vehicle->Initialize(ChCoordsys<>(ChVector3d(0, 0, 0.7), QUNIT));
        auto engine = ReadEngineJSON(GetVehicleDataFile("M113/powertrain/M113_EngineSimpleMap.json"));
        auto transmission =
            ReadTransmissionJSON(GetVehicleDataFile("M113/powertrain/M113_AutomaticTransmissionSimpleMap.json"));
        auto powertrain = chrono_types::make_shared<ChPowertrainAssembly>(engine, transmission);
        vehicle->InitializePowertrain(powertrain);
        vehicle->GetSystem()->SetCollisionSystemType(ChCollisionSystem::Type::BULLET);

        terrain = std::make_unique<RigidTerrain>(vehicle->GetSystem());
        auto patch_mat = chrono_types::make_shared<ChContactMaterialSMC>();
        patch_mat->SetFriction(0.9f);
        patch_mat->SetRestitution(0.01f);
        patch_mat->SetYoungModulus(2e7f);
        terrain->AddPatch(patch_mat, CSYSNORM, 20.0, 20.0);
        terrain->Initialize();
    };

    std::unique_ptr<TrackedVehicle> monitored, baseline;
    std::unique_ptr<RigidTerrain> terrain_monitored, terrain_baseline;
    make_vehicle(monitored, terrain_monitored);
    make_vehicle(baseline, terrain_baseline);
    monitored->MonitorContacts(TrackedCollisionFlag::ALL);

    DriverInputs inputs;
    inputs.m_throttle = 0.5;
    inputs.m_steering = 0.0;
    inputs.m_braking = 0.0;

    const double step = 1e-3;
    bool saw_gear_as_a = false;
    bool saw_any_gear_contact = false;
    for (int i = 0; i < 60; ++i) {
        const double t = monitored->GetChTime();
        terrain_monitored->Synchronize(t);
        terrain_baseline->Synchronize(t);
        monitored->Synchronize(t, inputs, *terrain_monitored);
        baseline->Synchronize(t, inputs, *terrain_baseline);
        terrain_monitored->Advance(step);
        terrain_baseline->Advance(step);
        monitored->Advance(step);
        baseline->Advance(step);

        // Enabling contact monitoring must not alter the physical state evolution.
        EXPECT_EQ(monitored->GetChassisBody()->GetPos(), baseline->GetChassisBody()->GetPos());
        EXPECT_EQ(monitored->GetChassisBody()->GetPosDt(), baseline->GetChassisBody()->GetPosDt());
        EXPECT_EQ(monitored->GetTrackAssembly(LEFT)->GetSprocket()->GetGearBody()->GetPos(),
                  baseline->GetTrackAssembly(LEFT)->GetSprocket()->GetGearBody()->GetPos());

        auto reporter = chrono_types::make_shared<IndependentSprocketTorqueReporter>(
            monitored->GetTrackAssembly(LEFT)->GetSprocket()->GetGearBody().get(),
            monitored->GetTrackAssembly(RIGHT)->GetSprocket()->GetGearBody().get());
        monitored->GetSystem()->GetContactContainer()->ReportAllContacts(reporter);

        if (reporter->count_L_a > 0 || reporter->count_R_a > 0)
            saw_gear_as_a = true;
        if (reporter->count_L_a + reporter->count_L_b + reporter->count_R_a + reporter->count_R_b > 0)
            saw_any_gear_contact = true;

        ExpectVecNear(monitored->GetSprocketResistiveTorque(LEFT), reporter->torque_L, 1e-10);
        ExpectVecNear(monitored->GetSprocketResistiveTorque(RIGHT), reporter->torque_R, 1e-10);
    }
    EXPECT_TRUE(saw_any_gear_contact);
    EXPECT_TRUE(saw_gear_as_a);
}
