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
#include <vector>

#include "gtest/gtest.h"

#include "chrono/fea/ChLinkNodeFrame.h"
#include "chrono/fea/ChMaterialShellANCF.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono_vehicle/ChVehicle.h"
#include "chrono_vehicle/chassis/ChRigidChassis.h"
#include "chrono_vehicle/tracked_vehicle/track_shoe/ChTrackShoeBandANCF.h"

using namespace chrono;
using namespace chrono::vehicle;

namespace chrono {
namespace vehicle {

class ChTrackShoeBandANCFTest : public ChTrackShoeBandANCF {
  public:
    ChTrackShoeBandANCFTest(const std::string& name, unsigned int n_len, unsigned int n_wid)
        : ChTrackShoeBandANCF(name, ElementType::ANCF_4, false), m_n_len(n_len), m_n_wid(n_wid) {}

    virtual GuidePinType GetType() const override { return GuidePinType::CENTRAL_PIN; }
    virtual double GetHeight() const override { return 0.06; }
    virtual double GetTreadMass() const override { return 2.0; }
    virtual double GetWebMass() const override { return 1.0; }
    virtual const ChVector3d& GetTreadInertia() const override { return m_tread_inertia; }
    virtual const ChVector3d& GetWebInertia() const override { return m_web_inertia; }
    virtual const ChVector3d& GetGuideBoxDimensions() const override { return m_guide_dims; }
    virtual double GetGuideBoxOffsetX() const override { return 0.0; }
    virtual double GetBeltWidth() const override { return 0.3; }
    virtual double GetToothTipLength() const override { return 0.04; }
    virtual double GetToothBaseLength() const override { return 0.06; }
    virtual double GetToothWidth() const override { return 0.08; }
    virtual double GetToothHeight() const override { return 0.03; }
    virtual double GetToothArcRadius() const override { return 0.02; }
    virtual double GetWebLength() const override { return 0.2; }
    virtual double GetWebThickness() const override { return 0.02; }
    virtual double GetTreadLength() const override { return 0.06; }
    virtual double GetTreadThickness() const override { return 0.02; }
    virtual const std::string& GetTreadVisualizationMeshName() const override { return m_mesh_name; }

    virtual unsigned int GetNumElementsLength() const override { return m_n_len; }
    virtual unsigned int GetNumElementsWidth() const override { return m_n_wid; }
    virtual double GetSteelLayerThickness() const override { return 0.004; }

    using ChTrackShoe::Initialize;
    void SetupMesh(std::shared_ptr<fea::ChMesh> mesh) {
        SetWebMesh(mesh);
        auto rubber = chrono_types::make_shared<fea::ChMaterialShellANCF>(1100.0, ChVector3d(1e7), ChVector3d(0.49),
                                                                          ChVector3d(1e7 / 2.98));
        auto steel = chrono_types::make_shared<fea::ChMaterialShellANCF>(7900.0, ChVector3d(2e11), ChVector3d(0.3),
                                                                         ChVector3d(2e11 / 2.6));
        SetWebMeshProperties(rubber, steel, 0.0, 0.0, 0.0, 0.05);
    }

    void RefreshInertia() { UpdateInertiaProperties(); }
    void ConnectTo(std::shared_ptr<ChTrackShoe> next, ChChassis* chassis) { Connect(next, nullptr, chassis, true); }

    ChVector3d FirstConnectionForce() const { return m_connections[0]->GetReaction2().force; }

    // Forces on this shoe body from the web nodes that are attached to it, one for each node across the width.
    std::vector<ChVector3d> ShoeSideForces() const {
        std::vector<ChVector3d> forces;
        for (const auto& connection : m_connections) {
            auto link = std::dynamic_pointer_cast<fea::ChLinkNodeFrame>(connection);
            if (link && link->GetConstrainedBodyFrame() == m_shoe)
                forces.push_back(link->GetReactionOnBody());
        }
        return forces;
    }

  private:
    unsigned int m_n_len;
    unsigned int m_n_wid;
    ChVector3d m_tread_inertia{0.02, 0.02, 0.02};
    ChVector3d m_web_inertia{0.01, 0.01, 0.01};
    ChVector3d m_guide_dims{0.03, 0.02, 0.04};
    std::string m_mesh_name;
};

}  // namespace vehicle
}  // namespace chrono

namespace {

class DummyVehicle : public ChVehicle {
  public:
    explicit DummyVehicle(ChSystem* sys) : ChVehicle("dummy", sys) {}
    virtual std::string GetTemplateName() const override { return "Dummy"; }
    virtual void Initialize(const ChCoordsys<>&, double = 0) override {}
    virtual void InitializeInertiaProperties() override {}
    virtual void UpdateInertiaProperties() override {}
};

class DummyChassis : public ChRigidChassis {
  public:
    explicit DummyChassis(const std::string& name) : ChRigidChassis(name, true) {}
    virtual double GetBodyMass() const override { return 100.0; }
    virtual ChFrame<> GetBodyCOMFrame() const override { return ChFrame<>(); }
    virtual ChMatrix33<> GetBodyInertia() const override { return ChMatrix33<>(10.0); }
    virtual ChCoordsys<> GetLocalDriverCoordsys() const override { return ChCoordsys<>(); }
};

}  // namespace

TEST(ANCFTrackShoeTest, PerShoeInertiaExcludesOtherShoes) {
    // Baseline: single shoe in its own mesh at x = 0.
    ChSystemSMC sys_single;
    DummyVehicle veh_single(&sys_single);
    auto chassis_single = chrono_types::make_shared<DummyChassis>("chassis");
    chassis_single->Initialize(&veh_single, ChCoordsys<>(), 0.0);

    auto mesh_single = chrono_types::make_shared<fea::ChMesh>();
    sys_single.Add(mesh_single);
    auto shoe_ref = chrono_types::make_shared<ChTrackShoeBandANCFTest>("shoe_ref", 1, 2);
    shoe_ref->SetupMesh(mesh_single);
    shoe_ref->Initialize(chassis_single, ChVector3d(0, 0, 0), QUNIT);
    shoe_ref->RefreshInertia();

    const ChFrame<> ref_com = shoe_ref->GetCOMFrame();
    const ChMatrix33<> ref_inertia = shoe_ref->GetInertia();

    // Shared mesh with two shoes far apart (x = 0 and x = 5 m).
    ChSystemSMC sys_pair;
    DummyVehicle veh_pair(&sys_pair);
    auto chassis_pair = chrono_types::make_shared<DummyChassis>("chassis");
    chassis_pair->Initialize(&veh_pair, ChCoordsys<>(), 0.0);

    auto mesh_pair = chrono_types::make_shared<fea::ChMesh>();
    sys_pair.Add(mesh_pair);
    auto shoe0 = chrono_types::make_shared<ChTrackShoeBandANCFTest>("shoe0", 1, 2);
    auto shoe1 = chrono_types::make_shared<ChTrackShoeBandANCFTest>("shoe1", 1, 2);
    shoe0->SetupMesh(mesh_pair);
    shoe1->SetupMesh(mesh_pair);
    shoe0->Initialize(chassis_pair, ChVector3d(0, 0, 0), QUNIT);
    shoe1->Initialize(chassis_pair, ChVector3d(5.0, 0, 0), QUNIT);

    shoe0->RefreshInertia();
    shoe1->RefreshInertia();

    const ChFrame<> shoe0_com = shoe0->GetCOMFrame();
    const ChMatrix33<> shoe0_inertia = shoe0->GetInertia();
    const ChFrame<> shoe1_com = shoe1->GetCOMFrame();
    const ChMatrix33<> shoe1_inertia = shoe1->GetInertia();

    EXPECT_NEAR(shoe0_com.GetPos().x(), ref_com.GetPos().x(), 1e-12);
    EXPECT_NEAR(shoe0_com.GetPos().y(), ref_com.GetPos().y(), 1e-12);
    EXPECT_NEAR(shoe0_com.GetPos().z(), ref_com.GetPos().z(), 1e-12);
    EXPECT_NEAR(shoe1_com.GetPos().x(), ref_com.GetPos().x(), 1e-12);
    EXPECT_NEAR(shoe1_com.GetPos().y(), ref_com.GetPos().y(), 1e-12);
    EXPECT_NEAR(shoe1_com.GetPos().z(), ref_com.GetPos().z(), 1e-12);
    for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 3; ++c) {
            EXPECT_NEAR(shoe0_inertia(r, c), ref_inertia(r, c), 1e-10) << "shoe0 at (" << r << "," << c << ")";
            EXPECT_NEAR(shoe1_inertia(r, c), ref_inertia(r, c), 1e-10) << "shoe1 at (" << r << "," << c << ")";
        }
    }
}

TEST(ANCFTrackShoeTest, GetTensionSumsAllWidthConnections) {
    ChSystemSMC sys;
    sys.SetGravitationalAcceleration(VNULL);
    auto solver = chrono_types::make_shared<ChSolverSparseLU>();
    sys.SetSolver(solver);
    sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);

    DummyVehicle veh(&sys);
    auto chassis = chrono_types::make_shared<DummyChassis>("chassis");
    chassis->Initialize(&veh, ChCoordsys<>(), 0.0);

    auto mesh = chrono_types::make_shared<fea::ChMesh>();
    mesh->SetAutomaticGravity(false);
    sys.Add(mesh);

    auto shoe0 = chrono_types::make_shared<ChTrackShoeBandANCFTest>("shoe0", 1, 2);
    auto shoe1 = chrono_types::make_shared<ChTrackShoeBandANCFTest>("shoe1", 1, 2);
    shoe0->SetupMesh(mesh);
    shoe1->SetupMesh(mesh);
    // Spacing = ToothBaseLength (0.06) + WebLength (0.2) = 0.26 m
    shoe0->Initialize(chassis, ChVector3d(0, 0, 0), QUNIT);
    shoe1->Initialize(chassis, ChVector3d(0.26, 0, 0), QUNIT);
    shoe0->ConnectTo(shoe1, chassis.get());

    // Fix shoe0, pull shoe1 along +X so tension distributes across all 3 width nodes.
    shoe0->GetShoeBody()->SetFixed(true);
    unsigned int accum = shoe1->GetShoeBody()->AddAccumulator();

    for (int i = 0; i < 10; ++i) {
        shoe1->GetShoeBody()->EmptyAccumulator(accum);
        shoe1->GetShoeBody()->AccumulateForce(accum, ChVector3d(1000.0, 0, 0), shoe1->GetShoeBody()->GetPos(), false);
        sys.DoStepDynamics(1e-3);
    }

    const ChVector3d total_tension = shoe0->GetTension();
    const ChVector3d first_node = shoe0->FirstConnectionForce();

    // With 2 elements across the width (3 boundary nodes), total tension must include all 3 nodes
    // and therefore significantly exceed the single edge node reaction.
    EXPECT_GT(std::abs(first_node.x()), 1.0);
    EXPECT_GT(std::abs(total_tension.x()), 2.0 * std::abs(first_node.x()));

    // The total is the sum over exactly the nodes attached to this shoe: no node is missing and none is extra.
    const auto forces = shoe0->ShoeSideForces();
    ASSERT_EQ(forces.size(), 3u);
    ChVector3d sum(0);
    for (const auto& force : forces) {
        EXPECT_GT(std::abs(force.x()), 1.0);
        sum += force;
    }
    EXPECT_NEAR((total_tension - sum).Length(), 0.0, 1e-9 * sum.Length());
}
