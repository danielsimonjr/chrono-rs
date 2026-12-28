// =============================================================================
// PROJECT CHRONO - http://projectchrono.org
//
// Copyright (c) 2025 projectchrono.org
// All rights reserved.
//
// Use of this source code is governed by a BSD-style license that can be found
// in the LICENSE file at the top level of the distribution and at
// http://projectchrono.org/license-chrono.txt.
//
// =============================================================================
// Model instance ownership, placement and rollback using the Rust and Wasm fixtures.
// =============================================================================

#include <limits>
#include <sstream>
#include <stdexcept>

#include "gtest/gtest.h"
#include "chrono/functions/ChFunctionConst.h"
#include "chrono/functions/ChFunctionSetpoint.h"
#include "chrono/input_output/ChOutputASCII.h"
#include "chrono/physics/ChLoadsBody.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono_parsers/yaml/ChParserMbsYAML.h"

#ifdef CHRONO_FEA
    #include "chrono/fea/ChLinkNodeFrame.h"
    #include "chrono/fea/ChLinkNodeNode.h"
    #include "chrono/fea/ChLinkNodeSlopeFrame.h"
    #include "chrono/fea/ChBeamSectionEuler.h"
    #include "chrono/fea/ChMesh.h"
    #include "chrono/fea/ChNodeFEAxyzD.h"
#endif

namespace chrono {
namespace parsers {

class MbsInstanceFixture {
  public:
    // LoadModelData appends new names. Remove an old definition to exercise reuse of its name.
    static void ClearMotors(ChParserMbsYAML& parser) { parser.m_motor_params.clear(); }
    static void ClearControllers(ChParserMbsYAML& parser) { parser.m_load_controller_params.clear(); }

#ifdef CHRONO_FEA
    // The YAML reader does not yet support EULER_SIMPLE sections. Supply this model in memory.
    static void LoadBeam(ChParserMbsYAML& parser) {
        auto& beam = parser.m_beam_params["beam"];
        beam.section = chrono_types::make_shared<fea::ChBeamSectionEulerSimple>();
        beam.type = ChParserMbsYAML::FEABeamType::EULER;
        beam.start = VNULL;
        beam.end = VECT_X;
        beam.up = VECT_Z;
        beam.num_elements = 4;
        parser.m_model_loaded = true;
    }
#endif
};

}  // namespace parsers
}  // namespace chrono

#ifndef CH_MBS_FIXTURE_DIR
    #define CH_MBS_FIXTURE_DIR "rust/tests"
#endif

using namespace chrono;
using namespace chrono::parsers;

namespace {

class TestSystem : public ChSystemNSC {
  public:
    using ChSystem::Initialize;

    void AddBody(std::shared_ptr<ChBody> body) override {
        ChSystemNSC::AddBody(body);
        if (reject)
            throw std::runtime_error("Registration failed");
    }

    bool reject = false;
};

TEST(MbsInstances, RejectsWithoutPublishing) {
    TestSystem sys;
    ChParserMbsYAML parser;
    for (int i = 0; i < 2; ++i) {
        EXPECT_THROW(parser.Populate(sys), std::runtime_error);
        EXPECT_EQ(parser.GetNumInstances(), 0);
        EXPECT_TRUE(sys.GetBodies().empty());
        EXPECT_TRUE(sys.GetOtherPhysicsItems().empty());
        EXPECT_TRUE(parser.GetOutputComponents().bodies.empty());
    }
    parser.WriteOutput(0, 0);
    parser.LoadModelData(YAML::Load("model: {name: simple, angle_degrees: true, bodies: [{name: base, fixed: true, location: [0, 0, 0]}]}"));
    EXPECT_EQ(parser.Populate(sys), 0);
    auto first = parser.FindBodyByName("base");
    EXPECT_EQ(first, parser.FindBodyByName("base", 0));
    sys.reject = true;
    EXPECT_THROW(parser.Populate(sys), std::runtime_error);
    EXPECT_EQ(parser.GetNumInstances(), 1);
    EXPECT_EQ(parser.FindBodyByName("base"), first);
    EXPECT_THROW(parser.FindBodyByName("base", -1), std::runtime_error);
    EXPECT_THROW(parser.FindBodyByName("base", 1), std::runtime_error);
    ASSERT_EQ(sys.GetBodies().size(), 1u);
    EXPECT_EQ(sys.GetBodies()[0], first);
    EXPECT_EQ(sys.GetOtherPhysicsItems().size(), 1u);
    ASSERT_EQ(parser.GetOutputComponents().bodies.size(), 1u);
    EXPECT_EQ(parser.GetOutputComponents().bodies[0], first);
    sys.reject = false;
    EXPECT_EQ(parser.Populate(sys), 1);
}

struct TestParser : ChParserMbsYAML {
    void WriteTo(std::ostream& stream) {
        m_output_settings.format = ChOutput::Format::ASCII;
        m_output_db = chrono_types::make_shared<ChOutputASCII>(stream, ChOutput::Mode::FRAMES);
    }
};

struct Force : ChLoadController {
    ChVector3d GetLoad() const override { return VECT_X; }
};

struct Drive : ChMotorController {
    double GetActuation() const override { return 0.25; }
};

TEST(MbsInstances, ControllersAddedAfterPopulation) {
    TestSystem sys;
    ChParserMbsYAML parser;
    parser.LoadModelData(YAML::Load("model: {name: simple, angle_degrees: true, bodies: [{name: base, fixed: true, location: [0, 0, 0]}]}"));
    ASSERT_EQ(parser.Populate(sys, ChFramed(), "early_"), 0);
    parser.LoadModelData(YAML::LoadFile(CH_MBS_FIXTURE_DIR "/mbs-yaml-instances-model.yaml"));
    ASSERT_EQ(parser.Populate(sys, ChFramed(), "late_"), 1);
    EXPECT_THROW(parser.AttachLoadController(chrono_types::make_shared<Force>(), "push", 0), std::runtime_error);
    EXPECT_THROW(parser.AttachMotorController(chrono_types::make_shared<Drive>(), "spin", 0), std::runtime_error);

    // A broadcast reaches the later model even though the first one has neither controller.
    parser.ApplyLoadControllerLoads({{"push", VECT_Y}});
    parser.ApplyMotorControllerActuations({{"spin", 0.5}});
    const auto& loads = parser.GetOutputComponents().loads;
    ASSERT_EQ(loads.size(), 2u);
    auto load = std::dynamic_pointer_cast<ChLoadBodyForce>(loads.back());
    ASSERT_TRUE(load);
    EXPECT_EQ(load->GetName(), "late_push");
    EXPECT_DOUBLE_EQ((load->GetForce() - VECT_Y).Length(), 0);
    auto motors = parser.FindMotorsByName("spin");
    ASSERT_EQ(motors.size(), 1u);
    EXPECT_DOUBLE_EQ(motors.front()->GetMotorFunction()->GetVal(sys.GetChTime()), 0.5);
    EXPECT_THROW(parser.ApplyLoadControllerLoads({{"unknown", VECT_X}}), std::runtime_error);
    EXPECT_THROW(parser.ApplyMotorControllerActuations({{"unknown", 1.}}), std::runtime_error);
    EXPECT_THROW(parser.ApplyMotorControllerActuations({{"slide", 1.}}), std::runtime_error);
}

TEST(MbsInstances, MotorControlFollowsInstalledFunction) {
    TestParser parser;
    parser.LoadSimData(YAML::Load("simulation: {end_time: 1, gravity: [0.5, -1, -9.81]}"));
    parser.LoadSolverData(YAML::Load("chrono-version: 11.0\ncontact_method: SMC\nintegrator: {type: EULER_IMPLICIT_LINEARIZED, time_step: 1e-3}\nsolver: {type: SPARSE_LU}"));
    parser.LoadModelData(YAML::LoadFile(CH_MBS_FIXTURE_DIR "/mbs-yaml-instances-model.yaml"));
    auto sys = parser.CreateSystem();
    EXPECT_NO_THROW(parser.ApplyMotorControllerActuations({{"spin", 0.1}}));
    ASSERT_EQ(parser.Populate(*sys, ChFramed(), "first_"), 0);
    ASSERT_EQ(parser.Populate(*sys, ChFramed(), "second_"), 1);
    auto first = parser.FindMotorByName("spin", 0);
    auto second = parser.FindMotorByName("spin", 1);
    ASSERT_TRUE(first && second);
    second->SetMotorFunction(chrono_types::make_shared<ChFunctionConst>(2.0));
    // Reject a non-setpoint before a broadcast can treat it as a controller.
    ASSERT_THROW(parser.AttachMotorController(chrono_types::make_shared<Drive>(), "spin", 1), std::runtime_error);
    MbsInstanceFixture::ClearMotors(parser);
    parser.AttachMotorController(chrono_types::make_shared<Drive>(), "spin", 0);
    parser.ApplyMotorControllerActuations({{"spin", 0.75}});
    EXPECT_DOUBLE_EQ(first->GetMotorFunction()->GetVal(0), 0.75);
    EXPECT_DOUBLE_EQ(second->GetMotorFunction()->GetVal(0), 2.);
    first->SetMotorFunction(chrono_types::make_shared<ChFunctionConst>(3.0));
    EXPECT_THROW(parser.ApplyMotorControllerActuations({{"spin", 0.3}}), std::runtime_error);
    EXPECT_THROW(parser.DoStepDynamics(), std::runtime_error);
    EXPECT_DOUBLE_EQ(sys->GetChTime(), 0.);
    EXPECT_DOUBLE_EQ(first->GetMotorFunction()->GetVal(0), 3.);
    second->SetMotorFunction(chrono_types::make_shared<ChFunctionSetpoint>());
    parser.ApplyMotorControllerActuations({{"spin", -1.0}});
    EXPECT_DOUBLE_EQ(second->GetMotorFunction()->GetVal(0), -1.);
}

TEST(MbsInstances, ControllersRetainTheirLoadTypeAndFrame) {
    TestParser parser;
    parser.LoadSimData(YAML::Load("simulation: {end_time: 1, gravity: [0, 0, 0]}"));
    parser.LoadSolverData(YAML::Load("chrono-version: 11.0\ncontact_method: SMC\nintegrator: {type: EULER_IMPLICIT_LINEARIZED, time_step: 1e-3}\nsolver: {type: SPARSE_LU}"));
    parser.LoadModelData(YAML::Load(R"(
model:
  name: first
  angle_degrees: true
  bodies:
    - {name: body, mass: 1, location: [0, 0, 0], orientation: [90, 0, 0], inertia: {moments: [1, 1, 1]}}
  load_controllers:
    - {name: drive, type: FORCE, body: body, point: [0, 0, 0], local_point: true, local_load: true}
)"));
    auto sys = parser.CreateSystem();
    ASSERT_EQ(parser.Populate(*sys, ChFramed(), "a_"), 0);
    MbsInstanceFixture::ClearControllers(parser);
    parser.LoadModelData(YAML::Load("model: {name: second, load_controllers: [{name: drive, type: TORQUE, body: body, local_load: false}]}"));
    ASSERT_EQ(parser.Populate(*sys, ChFramed(), "b_"), 1);
    const auto& loads = parser.GetOutputComponents().loads;
    ASSERT_EQ(loads.size(), 2u);
    auto force = std::dynamic_pointer_cast<ChLoadBodyForce>(loads[0]);
    auto torque = std::dynamic_pointer_cast<ChLoadBodyTorque>(loads[1]);
    ASSERT_TRUE(force && torque);
    parser.ApplyLoadControllerLoads({{"drive", VECT_X}});
    force->ComputeQ(nullptr, nullptr);
    EXPECT_NEAR(force->GetQ()(1), 1, 1e-12);
    EXPECT_EQ(torque->GetTorque(), VECT_X);

    MbsInstanceFixture::ClearControllers(parser);
    parser.ApplyLoadControllerLoads({{"drive", VECT_Z}});
    EXPECT_EQ(force->GetForce(), VECT_Z);
    EXPECT_EQ(torque->GetTorque(), VECT_Z);
    parser.AttachLoadController(chrono_types::make_shared<Force>(), "drive", 0);
    parser.AttachLoadController(chrono_types::make_shared<Force>(), "drive", 1);
    parser.DoStepDynamics();
    EXPECT_EQ(force->GetForce(), VECT_X);
    EXPECT_EQ(torque->GetTorque(), VECT_X);
    EXPECT_NEAR(parser.FindBodyByName("body", 0)->GetPosDt().y(), 1e-3, 1e-12);
}

TEST(MbsInstances, RemovesOnlyOwnedRegistrations) {
    std::ostringstream text;
    TestParser parser;
    parser.LoadSimData(YAML::Load("simulation: {end_time: 1, gravity: [0.5, -1, -9.81]}"));
    parser.LoadSolverData(YAML::Load("chrono-version: 11.0\ncontact_method: SMC\nintegrator: {type: EULER_IMPLICIT_LINEARIZED, time_step: 1e-3}\nsolver: {type: SPARSE_LU}"));
    parser.LoadModelData(YAML::LoadFile(CH_MBS_FIXTURE_DIR "/mbs-yaml-instances-model.yaml"));
    auto sys = parser.CreateSystem();
    auto unrelated = chrono_types::make_shared<ChBody>();
    unrelated->SetPos(ChVector3d(5, 5, 5));
    sys->AddBody(unrelated);
    auto links = sys->GetLinks().size();
    auto other = sys->GetOtherPhysicsItems().size();

    EXPECT_EQ(parser.Populate(*sys, ChFramed(), "a_"), 0);
    auto links_per_model = sys->GetLinks().size() - links;
    EXPECT_EQ(parser.Populate(*sys, ChFramed(), "b_"), 1);
    EXPECT_EQ(parser.Populate(*sys, ChFramed(), "c_"), 2);
    auto retained = parser.FindBodyByName("b4", 2);
    auto motor = parser.FindMotorByName("spin", 2);
    EXPECT_NE(motor->GetMotorFunction(), parser.FindMotorByName("spin", 0)->GetMotorFunction());

    std::weak_ptr<Force> removed_load;
    std::weak_ptr<Drive> surviving_drive;
    {
        auto load = chrono_types::make_shared<Force>();
        removed_load = load;
        parser.AttachLoadController(load, "push", 1);
        auto drive = chrono_types::make_shared<Drive>();
        surviving_drive = drive;
        parser.AttachMotorController(drive, "spin", 2);
        parser.AttachMotorController(chrono_types::make_shared<Drive>(), "spin", 0);
        EXPECT_THROW(parser.AttachMotorController(drive, "spin", 2), std::runtime_error);
        EXPECT_THROW(parser.AttachLoadController(load, "push", 1), std::runtime_error);
    }
    parser.ApplyMotorControllerActuations({{"spin", 0.3}});
    EXPECT_DOUBLE_EQ(motor->GetMotorFunction()->GetVal(sys->GetChTime()), 0.3);

    ChSystemNSC wrong;
    EXPECT_THROW(parser.Depopulate(wrong, 1), std::runtime_error);
    EXPECT_THROW(parser.Depopulate(*sys, -1), std::runtime_error);
    EXPECT_THROW(parser.Depopulate(*sys, 3), std::runtime_error);
    EXPECT_EQ(parser.GetNumInstances(), 3);
    parser.Depopulate(*sys, 1);
    EXPECT_TRUE(removed_load.expired());
    EXPECT_EQ(parser.GetNumInstances(), 2);
    EXPECT_EQ(parser.FindBodyByName("b4", 1), retained);
    EXPECT_EQ(parser.FindMotorByName("spin"), motor);
    parser.Depopulate(*sys, 0);
    EXPECT_EQ(parser.GetNumInstances(), 1);
    EXPECT_EQ(parser.FindBodyByName("b4", 0), retained);
    EXPECT_EQ(parser.FindMotorByName("spin", 0), motor);
    EXPECT_EQ(sys->GetLinks().size(), links + links_per_model);
    EXPECT_EQ(sys->GetOtherPhysicsItems().size(), other + 1);
    EXPECT_EQ(parser.GetOutputComponents().bodies.size(), 8u);
    EXPECT_EQ(parser.GetOutputComponents().loads.size(), 2u);
    EXPECT_EQ(parser.GetOutputComponents().bushings.size(), 1u);
    EXPECT_EQ(parser.GetOutputComponents().rot_motors.size(), 1u);
    EXPECT_EQ(parser.GetOutputComponents().lin_motors.size(), 1u);
    parser.WriteTo(text);
    parser.WriteOutput(0, 0);
    EXPECT_EQ(text.str().find("a_b4"), std::string::npos);
    EXPECT_EQ(text.str().find("b_b4"), std::string::npos);
    EXPECT_NE(text.str().find("c_b4"), std::string::npos);
    EXPECT_FALSE(surviving_drive.expired());
    parser.DoStepDynamics();

    EXPECT_EQ(parser.Populate(*sys, ChFramed(), "d_"), 1);
    parser.Depopulate(*sys, 1);
    EXPECT_THROW(parser.Depopulate(*sys, 1), std::runtime_error);
    EXPECT_EQ(parser.FindBodyByName("b4"), retained);
    parser.Depopulate(*sys, 0);
    EXPECT_TRUE(surviving_drive.expired());
    EXPECT_THROW(parser.Depopulate(*sys, 0), std::runtime_error);
    EXPECT_EQ(parser.GetNumInstances(), 0);
    EXPECT_TRUE(parser.FindMotorsByName("spin").empty());
    EXPECT_TRUE(parser.FindBodiesByName("b4").empty());
    ASSERT_EQ(sys->GetBodies().size(), 1u);
    EXPECT_EQ(sys->GetBodies()[0], unrelated);
    EXPECT_EQ(sys->GetLinks().size(), links);
    EXPECT_EQ(sys->GetOtherPhysicsItems().size(), other);
    const auto& components = parser.GetOutputComponents();
    EXPECT_TRUE(components.bodies.empty());
    EXPECT_TRUE(components.joints.empty());
    EXPECT_TRUE(components.constraints.empty());
    EXPECT_TRUE(components.loads.empty());
    EXPECT_TRUE(components.bushings.empty());
    EXPECT_TRUE(components.tsdas.empty());
    EXPECT_TRUE(components.rsdas.empty());
    EXPECT_TRUE(components.rot_motors.empty());
    EXPECT_TRUE(components.lin_motors.empty());
    auto velocity = unrelated->GetPosDt();
    parser.DoStepDynamics();
    auto expected = velocity + sys->GetGravitationalAcceleration() * parser.GetTimestep();
    EXPECT_NEAR((unrelated->GetPosDt() - expected).Length(), 0, 1e-12);
}

#ifdef CHRONO_FEA
const ChFramed translated(ChVector3d(2, 3, 4), QUNIT);
const ChFramed rotated(ChVector3d(2, 3, 4), QuatFromAngleZ(CH_PI_2) * QuatFromAngleX(0.7));

TEST(MbsInstances, CablePlacementAndConstraintOwnership) {
    TestSystem sys;
    ChParserMbsYAML parser;
    auto model = YAML::LoadFile(CH_MBS_FIXTURE_DIR "/mbs-yaml-instances-cables.yaml");
    model["model"]["FEA"]["beams"][0]["end_point"][0] = 1.;
    model["model"]["bodies"][1]["location"][0] = 1.;
    parser.LoadModelData(model);
    std::vector<ChFramed> placements = {ChFramed(), ChFramed(), translated, rotated};
    for (size_t i = 0; i < placements.size(); ++i) {
        ASSERT_EQ(parser.Populate(sys, placements[i], std::to_string(i) + "_"), i);
        auto mesh = parser.FindMeshByName("cable");
        EXPECT_EQ(mesh, parser.FindMeshByName("cable", i));
        ASSERT_EQ(mesh->GetNumNodes(), 5u);
        for (int n = 0; n <= 4; ++n) {
            auto node = parser.FindNodeXYZ("cable", n, i);
            EXPECT_EQ(node, mesh->GetNode(n));
            EXPECT_EQ(node, parser.FindNodeXYZ("cable", n));
            if (i > 0)
                EXPECT_NE(node, parser.FindNodeXYZ("cable", n, 0));
            auto xyz = std::dynamic_pointer_cast<fea::ChNodeFEAxyzD>(node);
            ASSERT_TRUE(xyz);
            EXPECT_NEAR((xyz->GetPos() - placements[i] * ChVector3d(n * 0.25, 0, 0)).Length(), 0, 1e-12);
            EXPECT_NEAR((xyz->GetSlope1() - placements[i].TransformDirectionLocalToParent(VECT_X)).Length(), 0, 1e-12);
        }
        auto weight = parser.FindBodyByName("weight");
        auto ground = parser.FindBodyByName("ground");
        int owned = 0;
        for (auto& link : sys.GetLinks()) {
            if (auto frame = std::dynamic_pointer_cast<fea::ChLinkNodeFrame>(link)) {
                auto body = frame->GetConstrainedBodyFrame();
                if (body != weight && body != ground)
                    continue;
                EXPECT_EQ(frame->GetConstrainedNode(), mesh->GetNode(body == weight ? 4 : 0));
                EXPECT_NEAR((frame->GetConstrainedNode()->GetPos() - body->GetPos()).Length(), 0, 1e-12);
                ++owned;
            } else if (auto slope = std::dynamic_pointer_cast<fea::ChLinkNodeSlopeFrame>(link)) {
                if (slope->GetConstrainedBodyFrame() != weight)
                    continue;
                EXPECT_EQ(slope->GetConstrainedNode(), mesh->GetNode(4));
                ++owned;
            }
        }
        EXPECT_EQ(owned, 3);
    }
    sys.Initialize();
    for (auto& mesh : parser.FindMeshesByName("cable")) {
        auto element = std::dynamic_pointer_cast<fea::ChElementBeam>(mesh->GetElement(0));
        ASSERT_TRUE(element);
        EXPECT_NEAR(element->GetRestLength(), 0.25, 1e-12);
        EXPECT_NEAR(element->GetMass(), 0.25 * 1000 * CH_PI * std::pow(0.015 / 2, 2), 1e-12);
    }
    EXPECT_THROW(parser.FindNodeXYZ("cable", -1), std::runtime_error);
    EXPECT_THROW(parser.FindNodeXYZ("cable", 5), std::runtime_error);
    EXPECT_THROW(parser.FindNodeXYZ("cable", 0, -1), std::runtime_error);
    EXPECT_THROW(parser.FindNodeXYZ("cable", 0, 4), std::runtime_error);
    try {
        parser.FindNodeXYZrot("cable", 0);
        FAIL() << "Cable has no rotational nodes";
    } catch (const std::runtime_error& e) {
        EXPECT_NE(std::string(e.what()).find("cable"), std::string::npos);
        EXPECT_NE(std::string(e.what()).find("instance 3"), std::string::npos);
    }
    auto last = parser.FindNodeXYZ("cable", 0, 3);
    parser.Depopulate(sys, 0);
    EXPECT_EQ(last, parser.FindNodeXYZ("cable", 0, 2));
    EXPECT_EQ(parser.Populate(sys), 3);
    EXPECT_NE(last, parser.FindNodeXYZ("cable", 0));
    while (parser.GetNumInstances() > 0)
        parser.Depopulate(sys, 0);
    EXPECT_TRUE(sys.GetMeshes().empty());
    EXPECT_TRUE(sys.GetLinks().empty());
    EXPECT_TRUE(sys.GetOtherPhysicsItems().empty());
    EXPECT_TRUE(parser.GetOutputComponents().mesh_nodes.empty());
}

YAML::Node ConnectedCables() {
    auto model = YAML::LoadFile(CH_MBS_FIXTURE_DIR "/mbs-yaml-instances-cables.yaml");
    auto fea = model["model"]["FEA"];
    auto tail = YAML::Clone(fea["beams"][0]);
    tail["name"] = "tail";
    tail["start_point"][0] = 0.5;
    tail["end_point"][0] = 1.;
    fea["beams"].push_back(tail);
    fea["constraints"] = YAML::Load(R"(
        - name: join
          type: NODE_NODE
          node1: {mesh: cable, index: 5}
          node2: {mesh: tail, index: 1}
    )");
    return model;
}

TEST(MbsInstances, NodeNodeOwnsBothEndpointsOfEachInstance) {
    TestSystem sys;
    ChParserMbsYAML parser;
    parser.LoadModelData(ConnectedCables());
    std::vector<std::shared_ptr<fea::ChLinkNodeNode>> joints;
    for (const auto& frame : {ChFramed(), rotated}) {
        const int instance = parser.Populate(sys, frame);
        ASSERT_EQ(sys.GetLinks().size(), joints.size() + 1);
        auto joint = std::dynamic_pointer_cast<fea::ChLinkNodeNode>(sys.GetLinks().back());
        ASSERT_TRUE(joint);
        EXPECT_EQ(joint->GetNode1(), parser.FindNodeXYZ("cable", 4, instance));
        EXPECT_EQ(joint->GetNode2(), parser.FindNodeXYZ("tail", 0, instance));
        EXPECT_EQ(joint->GetNumConstraintsBilateral(), 3u);
        EXPECT_NEAR(joint->GetConstraintViolation().norm(), 0, 1e-12);
        joints.push_back(joint);
    }
    sys.SetGravitationalAcceleration(VNULL);
    sys.SetSolverType(ChSolver::Type::SPARSE_QR);
    sys.Initialize();
    ASSERT_TRUE(sys.DoStepDynamics(1e-4));
    auto end = joints[1]->GetNode2();
    end->SetPos(end->GetPos() + 0.25 * VECT_Z);
    EXPECT_NEAR(joints[1]->GetConstraintViolation()(2), -0.25, 1e-12);
    EXPECT_NEAR(joints[0]->GetConstraintViolation().norm(), 0, 1e-12);

    parser.Depopulate(sys, 0);
    ASSERT_EQ(sys.GetLinks().size(), 1u);
    EXPECT_EQ(joints[1]->GetNode2(), parser.FindNodeXYZ("tail", 0, 0));
    EXPECT_EQ(parser.Populate(sys), 1);
    EXPECT_NE(end, parser.FindNodeXYZ("tail", 0));
    parser.Depopulate(sys, 1);
    parser.Depopulate(sys, 0);
    EXPECT_TRUE(sys.GetLinks().empty());
    EXPECT_TRUE(sys.GetMeshes().empty());
}

TEST(MbsInstances, NodeNodeRejectsInvalidEndpointsWithoutPublishing) {
    struct Endpoint {
        const char* name;
        const char* mesh;
        int index;
        const char* reason = "Invalid node index or type";
    };
    const Endpoint invalid[] = {{"node1", "missing", 1},
                                {"node1", "cable", std::numeric_limits<int>::min()},
                                {"node2", "tail", 0},
                                {"node2", "tail", 6},
                                {"node2", "beam", 1},  // incompatible xyzrot node
                                {"node2", "cable", 5, "Identical endpoints"}};
    for (const auto& endpoint : invalid) {
        SCOPED_TRACE(endpoint.name);
        SCOPED_TRACE(endpoint.mesh);
        SCOPED_TRACE(endpoint.index);
        TestSystem sys;
        ChParserMbsYAML parser;
        auto model = ConnectedCables();
        auto node = model["model"]["FEA"]["constraints"][0][endpoint.name];
        node["mesh"] = endpoint.mesh;
        node["index"] = endpoint.index;
        parser.LoadModelData(model);
        MbsInstanceFixture::LoadBeam(parser);
        try {
            parser.Populate(sys);
            FAIL() << "Expected an invalid endpoint";
        } catch (const std::runtime_error& e) {
            EXPECT_NE(std::string(e.what()).find(endpoint.reason), std::string::npos) << e.what();
        }
        EXPECT_EQ(parser.GetNumInstances(), 0);
        EXPECT_TRUE(sys.GetLinks().empty());
        EXPECT_TRUE(sys.GetMeshes().empty());
        EXPECT_TRUE(sys.GetBodies().empty());
    }
}

TEST(MbsInstances, EulerPlacementAndNodeType) {
    TestSystem sys;
    ChParserMbsYAML parser;
    MbsInstanceFixture::LoadBeam(parser);
    std::vector<ChFramed> placements = {ChFramed(), translated, rotated};
    for (size_t i = 0; i < placements.size(); ++i)
        ASSERT_EQ(parser.Populate(sys, placements[i], std::to_string(i) + "_"), i);
    for (size_t i = 0; i < placements.size(); ++i) {
        auto mesh = parser.FindMeshByName("beam", i);
        ASSERT_EQ(mesh->GetNumNodes(), 5u);
        for (int n = 0; n <= 4; ++n) {
            auto node = parser.FindNodeXYZrot("beam", n, i);
            EXPECT_EQ(node, mesh->GetNode(n));
            if (i > 0)
                EXPECT_NE(node, parser.FindNodeXYZrot("beam", n, 0));
            EXPECT_NEAR((node->GetPos() - placements[i] * ChVector3d(n * 0.25, 0, 0)).Length(), 0, 1e-12);
            EXPECT_NEAR((node->GetRot().Rotate(VECT_Y) - placements[i].TransformDirectionLocalToParent(VECT_Z)).Length(), 0, 1e-12);
        }
        EXPECT_THROW(parser.FindNodeXYZ("beam", 0, i), std::runtime_error);
    }
    auto last = parser.FindNodeXYZrot("beam", 0);
    EXPECT_EQ(last, parser.FindNodeXYZrot("beam", 0, 2));
    parser.Depopulate(sys, 1);
    EXPECT_EQ(last, parser.FindNodeXYZrot("beam", 0, 1));
    EXPECT_THROW(parser.FindNodeXYZrot("beam", -1), std::runtime_error);
    EXPECT_THROW(parser.FindNodeXYZrot("beam", 5), std::runtime_error);
    EXPECT_THROW(parser.FindNodeXYZrot("beam", 0, 2), std::runtime_error);
}
#endif

}  // namespace
