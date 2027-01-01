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

#include <memory>
#include <string>

#include "gtest/gtest.h"
#include "chrono/core/ChDataPath.h"
#include "chrono/fea/ChElementShellANCF_3423.h"
#include "chrono/fea/ChElementShellANCF_3833.h"
#include "chrono/fea/ChNodeFEAxyzD.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono_vehicle/ChVehicle.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/chassis/RigidChassis.h"
#include "chrono_vehicle/tracked_vehicle/track_assembly/TrackAssemblyBandANCF.h"
#include "chrono_vehicle/utils/ChVehicleUtilsJSON.h"

using namespace chrono;
using namespace chrono::fea;
using namespace chrono::vehicle;

namespace {

void SetVec3(rapidjson::Value& arr, double x, double y, double z) {
    arr[0u].SetDouble(x);
    arr[1u].SetDouble(y);
    arr[2u].SetDouble(z);
}

class MinimalVehicle : public ChVehicle {
  public:
    MinimalVehicle(ChSystem* sys) : ChVehicle("MinimalVehicle", sys) {}
    std::string GetTemplateName() const override { return "MinimalVehicle"; }
    void InitializeInertiaProperties() override {}
    void UpdateInertiaProperties() override {}
};

struct BuiltBelt {
    std::unique_ptr<ChSystemSMC> sys;
    std::unique_ptr<MinimalVehicle> veh;
    std::shared_ptr<RigidChassis> chassis;
    std::shared_ptr<TrackAssemblyBandANCF> assembly;
};

BuiltBelt BuildAssemblyWithMaterials(double steel_rho,
                                     double steel_E,
                                     double steel_nu,
                                     double steel_G,
                                     double rubber_rho) {
    rapidjson::Document d;
    ReadFileJSON(GetVehicleDataFile("M113/track_assembly/M113_TrackAssemblyBandANCF_Left.json"), d);
    EXPECT_FALSE(d.IsNull());

    auto& steel = d["Layer Materials"]["Steel"];
    steel["Density"].SetDouble(steel_rho);
    SetVec3(steel["E"], steel_E, steel_E, steel_E);
    SetVec3(steel["nu"], steel_nu, steel_nu, steel_nu);
    SetVec3(steel["G"], steel_G, steel_G, steel_G);

    auto& rubber = d["Layer Materials"]["Rubber"];
    rubber["Density"].SetDouble(rubber_rho);

    BuiltBelt out;
    out.sys = chrono_types::make_unique<ChSystemSMC>();
    out.sys->SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    out.veh = chrono_types::make_unique<MinimalVehicle>(out.sys.get());
    out.chassis = chrono_types::make_shared<RigidChassis>(GetVehicleDataFile("M113/chassis/M113_Chassis.json"));
    out.chassis->Initialize(out.veh.get(), ChCoordsys<>(VNULL, QUNIT), 0.0);

    out.assembly = chrono_types::make_shared<TrackAssemblyBandANCF>(d);
    out.assembly->SetContactSurfaceType(ChTrackAssemblyBandANCF::ContactSurfaceType::NONE);
    static_cast<ChTrackAssembly*>(out.assembly.get())->Initialize(out.chassis, ChVector3d(0.0, 1.0795, 0.0));
    out.assembly->GetMesh()->InitializePhase(ChPhysicsItem::InitPhase::STATE);
    out.sys->Setup();
    out.sys->Update(UpdateFlags::UPDATE_ALL);
    return out;
}

double ElementElasticForceNorm(const std::shared_ptr<ChElementBase>& elem) {
    auto node0 = std::dynamic_pointer_cast<ChNodeFEAxyzD>(elem->GetNode(0));
    if (!node0) {
        ADD_FAILURE() << "The first node of the element is not a ChNodeFEAxyzD";
        return 0.0;
    }
    const ChVector3d orig = node0->GetPos();
    node0->SetPos(orig + ChVector3d(1e-4, 0.0, 0.0));
    ChVectorDynamic<> F(elem->GetNumCoordsPosLevel());
    F.setZero();
    elem->ComputeInternalForces(F);
    node0->SetPos(orig);
    return F.norm();
}

}  // namespace

TEST(TrackAssemblyBandANCFSteelMaterial, AppliesJsonSteelDensityAndModuli) {
    SetChronoDataPath(CH_TRACK_DATA);
    SetVehicleDataPath(std::string(CH_TRACK_DATA) + "vehicle/");

    auto beltA = BuildAssemblyWithMaterials(8150.0, 195.0e9, 0.28, 76.0e9, 1150.0);
    auto beltB = BuildAssemblyWithMaterials(6400.0, 390.0e9, 0.28, 152.0e9, 1150.0);

    auto meshA = beltA.assembly->GetMesh();
    auto meshB = beltB.assembly->GetMesh();
    ASSERT_NE(meshA, nullptr);
    ASSERT_NE(meshB, nullptr);
    ASSERT_GT(meshA->GetNumElements(), 0u);
    ASSERT_GT(meshB->GetNumElements(), 0u);

    auto elemA = meshA->GetElement(0);
    auto elemB = meshB->GetElement(0);

    if (auto shellA = std::dynamic_pointer_cast<ChElementShellANCF_3423>(elemA)) {
        auto shellB = std::dynamic_pointer_cast<ChElementShellANCF_3423>(elemB);
        ASSERT_NE(shellB, nullptr);
        ASSERT_EQ(shellA->GetNumLayers(), 3u);
        EXPECT_DOUBLE_EQ(shellA->GetLayer(0).GetMaterial()->GetDensity(), 1150.0);
        EXPECT_DOUBLE_EQ(shellA->GetLayer(1).GetMaterial()->GetDensity(), 8150.0);
        EXPECT_DOUBLE_EQ(shellA->GetLayer(2).GetMaterial()->GetDensity(), 1150.0);

        EXPECT_DOUBLE_EQ(shellB->GetLayer(0).GetMaterial()->GetDensity(), 1150.0);
        EXPECT_DOUBLE_EQ(shellB->GetLayer(1).GetMaterial()->GetDensity(), 6400.0);
        EXPECT_DOUBLE_EQ(shellB->GetLayer(2).GetMaterial()->GetDensity(), 1150.0);
    } else if (auto shellA8 = std::dynamic_pointer_cast<ChElementShellANCF_3833>(elemA)) {
        auto shellB8 = std::dynamic_pointer_cast<ChElementShellANCF_3833>(elemB);
        ASSERT_NE(shellB8, nullptr);
        ASSERT_EQ(shellA8->GetNumLayers(), 3u);
        EXPECT_DOUBLE_EQ(shellA8->GetLayer(0).GetMaterial()->GetDensity(), 1150.0);
        EXPECT_DOUBLE_EQ(shellA8->GetLayer(1).GetMaterial()->GetDensity(), 8150.0);
        EXPECT_DOUBLE_EQ(shellA8->GetLayer(2).GetMaterial()->GetDensity(), 1150.0);

        EXPECT_DOUBLE_EQ(shellB8->GetLayer(0).GetMaterial()->GetDensity(), 1150.0);
        EXPECT_DOUBLE_EQ(shellB8->GetLayer(1).GetMaterial()->GetDensity(), 6400.0);
        EXPECT_DOUBLE_EQ(shellB8->GetLayer(2).GetMaterial()->GetDensity(), 1150.0);
    } else {
        FAIL() << "Unexpected ANCF shell element type";
    }

    const double fA = ElementElasticForceNorm(elemA);
    const double fB = ElementElasticForceNorm(elemB);
    EXPECT_GT(fA, 0.0);
    // Doubling the steel layer E and G must substantially increase elastic restoring force.
    EXPECT_GT(fB, 1.5 * fA) << "fA=" << fA << " fB=" << fB;
}
