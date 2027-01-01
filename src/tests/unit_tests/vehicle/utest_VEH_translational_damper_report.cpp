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
#include <memory>
#include <string>

#include "gtest/gtest.h"
#include "chrono/core/ChDataPath.h"
#include "chrono/physics/ChLinkRSDA.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono_vehicle/ChVehicle.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/chassis/RigidChassis.h"
#include "chrono_vehicle/tracked_vehicle/suspension/TranslationalDamperSuspension.h"
#include "chrono_vehicle/utils/ChVehicleUtilsJSON.h"

using namespace chrono;
using namespace chrono::vehicle;

namespace {

class MinimalVehicle : public ChVehicle {
  public:
    explicit MinimalVehicle(ChSystem* sys) : ChVehicle("MinimalVehicle", sys) {}
    std::string GetTemplateName() const override { return "MinimalVehicle"; }
    void InitializeInertiaProperties() override {}
    void UpdateInertiaProperties() override {}
};

void CheckSuspensionReport(bool include_rotational_damper) {
    SetChronoDataPath(CH_TRACK_DATA);
    SetVehicleDataPath(std::string(CH_TRACK_DATA) + "vehicle/");

    rapidjson::Document d;
    ReadFileJSON(GetVehicleDataFile("M113/suspension/M113_TranslationalDamperSuspension_Left.json"), d);
    ASSERT_FALSE(d.IsNull());

    if (!include_rotational_damper && d["Torsional Spring"].HasMember("Damping Coefficient")) {
        d["Torsional Spring"].RemoveMember("Damping Coefficient");
    }

    ChSystemSMC sys;
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    MinimalVehicle veh(&sys);
    auto chassis = chrono_types::make_shared<RigidChassis>(GetVehicleDataFile("M113/chassis/M113_Chassis.json"));
    chassis->Initialize(&veh, ChCoordsys<>(VNULL, QUNIT), 0.0);
    chassis->SetFixed(true);

    auto susp = chrono_types::make_shared<TranslationalDamperSuspension>(d, true, false);
    susp->Initialize(chassis, ChVector3d(-0.655, 1.0795, -0.215), nullptr);

    // Step dynamics so the torsion-bar arm deflects with nonzero angle and angular velocity.
    for (int i = 0; i < 20; ++i) {
        sys.DoStepDynamics(1e-3);
    }

    std::shared_ptr<ChLinkRSDA> spring;
    std::shared_ptr<ChLinkRSDA> damper;
    for (const auto& link : sys.GetLinks()) {
        auto rsda = std::dynamic_pointer_cast<ChLinkRSDA>(link);
        if (!rsda)
            continue;
        if (rsda->GetName().find("_spring") != std::string::npos)
            spring = rsda;
        else if (rsda->GetName().find("_damper") != std::string::npos)
            damper = rsda;
    }

    ASSERT_NE(spring, nullptr);
    if (include_rotational_damper) {
        ASSERT_NE(damper, nullptr);
    } else {
        ASSERT_EQ(damper, nullptr);
    }

    const double theta = susp->GetCarrierAngle();
    const double omega = spring->GetVelocity();
    ASSERT_GT(std::abs(theta), 1e-4);
    ASSERT_GT(std::abs(omega), 1e-3);

    const auto report = susp->ReportSuspensionForce();
    EXPECT_DOUBLE_EQ(report.spring_displ, theta);
    EXPECT_DOUBLE_EQ(report.spring_displ, spring->GetAngle());
    EXPECT_DOUBLE_EQ(report.spring_velocity, omega);

    const double expected_torque = spring->GetTorque() + (damper ? damper->GetTorque() : 0.0);
    if (damper) {
        EXPECT_GT(std::abs(damper->GetTorque()), 1e-3);
    }
    EXPECT_DOUBLE_EQ(report.spring_ft, expected_torque);
}

}  // namespace

TEST(TranslationalDamperSuspensionReport, WithRotationalDamperDoesNotDoubleKinematics) {
    CheckSuspensionReport(true);
}

TEST(TranslationalDamperSuspensionReport, WithoutRotationalDamperMatchesSpring) {
    CheckSuspensionReport(false);
}
