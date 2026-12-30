// =============================================================================
// PROJECT CHRONO - http://projectchrono.org
//
// Use of this source code is governed by a BSD-style license that can be found
// in the LICENSE file at the top level of the distribution.
// =============================================================================
//
// Moving frames of dual FEA tires and supported nodes of reduced solid tires.
//
// =============================================================================

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <stdexcept>
#include <unordered_set>

#include "gtest/gtest.h"

#include "chrono/collision/ChCollisionShapeBox.h"
#include "chrono/fea/ChContactSurfaceMesh.h"
#include "chrono/fea/ChContactSurfaceNodeCloud.h"
#include "chrono/fea/ChLinkNodeFrame.h"
#include "chrono/fea/ChMeshFileLoader.h"
#include "chrono/fea/ChNodeFEAxyzD.h"
#include "chrono/fea/ChNodeFEAxyzrot.h"
#include "chrono/physics/ChLinkMate.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono/solver/ChIterativeSolverLS.h"

#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/utils/ChVehicleUtilsJSON.h"
#include "chrono_vehicle/wheeled_vehicle/ChSpindle.h"
#include "chrono_vehicle/wheeled_vehicle/tire/ANCFToroidalTire.h"
#include "chrono_vehicle/wheeled_vehicle/tire/ReissnerToroidalTire.h"
#include "chrono_vehicle/wheeled_vehicle/tire/SolidFEATire.h"
#include "chrono_vehicle/wheeled_vehicle/wheel/Wheel.h"

using namespace chrono;
using namespace chrono::fea;
using namespace chrono::vehicle;

namespace {

struct Mount {
    ChSystemSMC system;
    std::shared_ptr<ChSpindle> spindle = chrono_types::make_shared<ChSpindle>();
    std::shared_ptr<ChWheel> wheel =
        chrono_types::make_shared<vehicle::Wheel>(GetVehicleDataFile("hmmwv/wheel/HMMWV_Wheel.json"));

    Mount(VehicleSide side, double offset, bool moving) {
        if (moving) {
            spindle->SetPos({0.3, -0.2, 0.6});
            spindle->SetRot(QuatFromAngleAxis(0.4, ChVector3d(1, 2, 3).GetNormalized()));
            spindle->SetPosDt({1.5, -0.25, 0.1});
            spindle->SetAngVelParent({0.2, 7.0, -0.3});
        } else {
            spindle->SetFixed(true);
        }
        system.AddBody(spindle);
        wheel->Initialize(nullptr, spindle, side, offset);
    }
};

template <class Tire>
std::shared_ptr<Tire> Attach(Mount& mount, bool triangles, int family = 13) {
    auto tire = chrono_types::make_shared<Tire>("toroidal");
    tire->SetRimRadius(0.3);
    tire->SetHeight(0.15);
    tire->SetThickness(0.012);
    tire->SetDivCircumference(6);
    tire->SetDivWidth(4);
    if (triangles)
        tire->SetContactSurfaceType(ChTire::ContactSurfaceType::TRIANGLE_MESH, 0.004, family);
    else if (family != 13)
        tire->SetContactSurfaceType(ChTire::ContactSurfaceType::NODE_CLOUD, 0.01, family);
    static_cast<ChTire&>(*tire).Initialize(mount.wheel);
    mount.system.Setup();
    mount.system.Update(0., UpdateFlags::UPDATE_ALL);
    return tire;
}

std::pair<ChVector3d, ChVector3d> State(const std::shared_ptr<ChNodeFEAbase>& node) {
    if (auto xyz = std::dynamic_pointer_cast<ChNodeFEAxyz>(node))
        return {xyz->GetPos(), xyz->GetPosDt()};
    auto frame = std::dynamic_pointer_cast<ChNodeFEAxyzrot>(node);
    return {frame->GetPos(), frame->GetPosDt()};
}

template <class Tire>
void CheckOffsets() {
    double max_pos = 0, max_vel = 0, max_rim = 0;
    for (auto side : {LEFT, RIGHT}) {
        for (bool triangles : {false, true}) {
            Mount reference(side, 0., true);
            auto original = Attach<Tire>(reference, triangles);
            for (double offset : {-0.1, 0.1}) {
                Mount mount(side, offset, true);
                auto tire = Attach<Tire>(mount, triangles);
                const auto arm = ChVector3d(0, side == RIGHT ? -offset : offset, 0);
                const auto delta = mount.spindle->GetRot().Rotate(arm);
                const auto speed = mount.spindle->GetAngVelParent().Cross(delta);
                EXPECT_LE((mount.wheel->GetPos() - reference.wheel->GetPos() - delta).Length(), 1e-12);
                EXPECT_LE((mount.wheel->GetState().lin_vel - reference.wheel->GetState().lin_vel - speed).Length(), 1e-12);
                EXPECT_EQ(tire->GetPressure(), original->GetPressure());
                EXPECT_NEAR(tire->GetTireMass(), original->GetTireMass(), 1e-10);
                EXPECT_EQ(tire->GetContactMaterial()->GetSlidingFriction(),
                          original->GetContactMaterial()->GetSlidingFriction());
                if (triangles)
                    EXPECT_TRUE(std::dynamic_pointer_cast<ChContactSurfaceMesh>(tire->GetContactSurface()));
                else
                    EXPECT_TRUE(std::dynamic_pointer_cast<ChContactSurfaceNodeCloud>(tire->GetContactSurface()));
                auto mesh = tire->GetMesh();
                ASSERT_EQ(mesh->GetNumNodes(), original->GetMesh()->GetNumNodes());
                ASSERT_EQ(mesh->GetNumElements(), original->GetMesh()->GetNumElements());
                for (unsigned int i = 0; i < mesh->GetNumNodes(); ++i) {
                    auto a = State(original->GetMesh()->GetNodes()[i]);
                    auto b = State(mesh->GetNodes()[i]);
                    max_pos = std::max(max_pos, (b.first - a.first - delta).Length());
                    max_vel = std::max(max_vel, (b.second - a.second - speed).Length());
                }
                for (unsigned int i = 0; i < mesh->GetNumElements(); ++i) {
                    auto a = original->GetMesh()->GetElement(i);
                    auto b = mesh->GetElement(i);
                    ASSERT_EQ(a->GetNumNodes(), b->GetNumNodes());
                    for (unsigned int j = 0; j < a->GetNumNodes(); ++j)
                        EXPECT_EQ(a->GetNode(j)->GetIndex(), b->GetNode(j)->GetIndex());
                }
                const auto& initial = reference.system.GetLinks();
                const auto& links = mount.system.GetLinks();
                ASSERT_EQ(links.size(), initial.size());
                ASSERT_FALSE(links.empty());
                size_t anchors = 0;
                for (size_t i = 0; i < links.size(); ++i) {
                    max_rim = std::max(max_rim, links[i]->GetConstraintViolation().norm());
                    if (auto link = std::dynamic_pointer_cast<ChLinkNodeFrame>(links[i])) {
                        auto base = std::dynamic_pointer_cast<ChLinkNodeFrame>(initial[i]);
                        EXPECT_LE((link->GetAttachReference().pos - base->GetAttachReference().pos - arm).Length(), 1e-12);
                        ++anchors;
                    } else if (auto mate = std::dynamic_pointer_cast<ChLinkMateGeneric>(links[i])) {
                        auto base = std::dynamic_pointer_cast<ChLinkMateGeneric>(initial[i]);
                        EXPECT_LE((mate->GetFrame2Rel().GetPos() - base->GetFrame2Rel().GetPos() - arm).Length(), 1e-12);
                        ++anchors;
                    }
                }
                EXPECT_EQ(anchors, tire->GetConnectedNodes().size());
            }
        }
    }
    std::cout << "Max position, velocity and rim errors: " << max_pos << ", " << max_vel << ", " << max_rim << "\n";
    EXPECT_LE(max_pos, 1e-12);
    EXPECT_LE(max_vel, 1e-12);
    EXPECT_LE(max_rim, 1e-12);
}

TEST(FEATires, ANCFOffsets) {
    CheckOffsets<ANCFToroidalTire>();
}

TEST(FEATires, ReissnerOffsets) {
    CheckOffsets<ReissnerToroidalTire>();
}

template <class Tire>
void CheckFamilies() {
    for (int family : {0, 7, 13, 14}) {
        for (bool triangles : {false, true}) {
            Mount mount(LEFT, 0, false);
            auto tire = Attach<Tire>(mount, triangles, family);
            auto surface = tire->GetContactSurface();
            size_t count = 0;
            auto check = [&](const auto& primitives) {
                for (const auto& primitive : primitives) {
                    auto model = primitive->GetCollisionModel();
                    EXPECT_EQ(model->GetFamily(), family);
                    EXPECT_TRUE(model->CollidesWith(family));
                    ++count;
                }
            };
            if (triangles) {
                auto faces = std::dynamic_pointer_cast<ChContactSurfaceMesh>(surface);
                ASSERT_TRUE(faces);
                check(faces->GetTrianglesXYZ());
                check(faces->GetTrianglesXYZRot());
            } else {
                auto nodes = std::dynamic_pointer_cast<ChContactSurfaceNodeCloud>(surface);
                ASSERT_TRUE(nodes);
                check(nodes->GetNodes());
                check(nodes->GetNodesRot());
            }
            EXPECT_GT(count, 0u);
        }
    }
}

TEST(FEATires, CollisionFamilies) {
    CheckFamilies<ANCFToroidalTire>();
    CheckFamilies<ReissnerToroidalTire>();
    for (int invalid : {-1, 15}) {
        Mount mount(LEFT, 0, false);
        EXPECT_THROW(Attach<ANCFToroidalTire>(mount, false, invalid), std::invalid_argument);
        EXPECT_EQ(mount.system.GetNumMeshes(), 0u);
    }
}

TEST(FEATires, CollisionFamilyFilter) {
    auto contacts = [](int excluded) {
        Mount mount(LEFT, 0, false);
        mount.system.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
        auto box = chrono_types::make_shared<ChBody>();
        box->SetFixed(true);
        auto material = chrono_types::make_shared<ChContactMaterialSMC>();
        box->AddCollisionShape(chrono_types::make_shared<ChCollisionShapeBox>(material, 0.1, 0.1, 0.1));
        box->EnableCollision(true);
        if (excluded >= 0)
            box->GetCollisionModel()->DisallowCollisionsWith(excluded);
        mount.system.AddBody(box);
        auto tire = Attach<ANCFToroidalTire>(mount, false, 7);
        // Overlap node 0 (radius 0.01 m) by 0.005 m regardless of discretization.
        box->SetPos(State(tire->GetMesh()->GetNodes()[0]).first - ChVector3d(0, 0, 0.055));
        mount.system.ComputeCollisions();
        return mount.system.GetNumContacts();
    };
    auto baseline = contacts(-1);
    EXPECT_GT(baseline, 0u);
    EXPECT_EQ(contacts(7), 0u);
    EXPECT_EQ(contacts(0), baseline);
}

struct MeasuredTire : ANCFToroidalTire {
    using ANCFToroidalTire::ANCFToroidalTire;
    using ChPart::AddInertiaProperties;
};

TEST(FEATires, VehicleAggregationCountsWheelOffsetOnce) {
    Mount centered(LEFT, 0., false);
    auto reference = Attach<MeasuredTire>(centered, false);
    ASSERT_GT(reference->GetMass(), 0.);
    for (bool moving : {false, true}) {
        for (auto side : {LEFT, RIGHT}) {
            Mount mount(side, 0.1, moving);
            auto tire = Attach<MeasuredTire>(mount, false);
            EXPECT_LE(tire->GetCOMFrame().GetPos().Length(), 1e-12);
            EXPECT_LE((tire->GetInertia() - reference->GetInertia()).norm(), 1e-10);
            EXPECT_LE((tire->GetTireInertia() - reference->GetTireInertia()).Length(), 1e-10);

            double mass;
            ChVector3d center;
            ChMatrix33<> world;
            tire->GetMesh()->ComputeMassProperties(mass, center, world);
            ChVector3d first_moment(0);
            ChMatrix33<> inertia(0.);
            tire->AddInertiaProperties(first_moment, inertia);
            EXPECT_LE((first_moment / mass - mount.wheel->GetPos()).Length(), 1e-12);
            EXPECT_LE((first_moment / mass - center).Length(), 1e-12);
            EXPECT_LE((inertia - world).norm(), 1e-10);
        }
    }
}

template <class Tire>
void CheckRimMoment() {
    Mount mount(RIGHT, 0.1, true);
    auto tire = Attach<Tire>(mount, false);
    for (auto& link : mount.system.GetLinks()) {
        auto point = std::dynamic_pointer_cast<ChLinkNodeFrame>(link);
        if (!point && !std::dynamic_pointer_cast<ChLinkMateGeneric>(link))
            continue;
        ChVectorDynamic<> lambda(6);
        lambda << 1., 2., 3., 0., 0., 0.;
        link->IntStateScatterReactions(0, lambda);
        const auto frame = point ? point->GetFrameNodeAbs() : link->GetFrame2Abs();
        const auto reaction = link->GetReaction2();
        const auto force = frame.TransformDirectionLocalToParent(reaction.force);
        const auto couple = frame.TransformDirectionLocalToParent(reaction.torque);
        const auto load = tire->ReportTireForce(nullptr);
        // Reconstruct the moment about the spindle from the reported application point.
        const auto arm = load.point - mount.spindle->GetPos();
        const auto direct = Vcross(frame.GetPos() - mount.spindle->GetPos(), force) + couple;
        ASSERT_GT(Vcross(arm, force).Length(), 1e-4);
        EXPECT_LE((load.point - mount.wheel->GetPos()).Length(), 1e-12);
        EXPECT_LE((load.force - force).Length(), 1e-12);
        EXPECT_LE((load.moment + Vcross(arm, load.force) - direct).Length(), 1e-12);
        return;
    }
    FAIL() << "No rim connection";
}

TEST(FEATires, MomentAtWheelCenter) {
    CheckRimMoment<ANCFToroidalTire>();
    CheckRimMoment<ReissnerToroidalTire>();
}

template <class Tire>
void CheckRates() {
    double max_speed = 0, max_rotation = 0;
    for (int mode = 0; mode < 5; ++mode) {
        Mount mount(LEFT, 0., true);
        auto velocity = mode == 1 || mode == 4 ? ChVector3d(1.5, -0.25, 0.1) : VNULL;
        auto omega = mode < 2 ? VNULL : ChVector3d(0.2, 7., -0.3) * (mode == 3 ? -1. : 1.);
        mount.spindle->SetPosDt(velocity);
        mount.spindle->SetAngVelParent(omega);
        auto tire = Attach<Tire>(mount, false);
        auto mesh = tire->GetMesh();
        ASSERT_EQ(mesh->GetNumNodes(), 30);
        for (const auto& node : mesh->GetNodes()) {
            auto state = State(node);
            const auto expected = velocity + omega.Cross(state.first - mount.spindle->GetPos());
            max_speed = std::max(max_speed, (state.second - expected).Length());
            if (auto d = std::dynamic_pointer_cast<ChNodeFEAxyzD>(node)) {
                max_rotation = std::max(max_rotation, (d->GetSlope1Dt() - omega.Cross(d->GetSlope1())).Length());
            } else {
                auto frame = std::dynamic_pointer_cast<ChNodeFEAxyzrot>(node);
                ASSERT_TRUE(frame);
                max_rotation = std::max(max_rotation, (frame->GetAngVelParent() - omega).Length());
            }
        }
        // A node attached to the rim must have zero relative translational speed.
        for (const auto& node : tire->GetConnectedNodes()) {
            const auto state = State(node);
            auto local = mount.spindle->TransformPointParentToLocal(state.first);
            max_speed = std::max(max_speed, (state.second - mount.spindle->PointSpeedLocalToParent(local)).Length());
        }
        if (mode == 4) {
            // Advance the moving wheel once. The rim stays attached while the pressure
            // accelerates the unrestrained part of the tire.
            mount.system.SetSolver(chrono_types::make_shared<ChSolverSparseLU>());
            ASSERT_TRUE(mount.system.DoStepDynamics(1e-7, false));
            double gap = 0.;
            for (const auto& link : mount.system.GetLinks()) {
                const double error = link->GetConstraintViolation().norm();
                ASSERT_TRUE(std::isfinite(error));
                gap = std::max(gap, error);
            }
            EXPECT_LT(gap, 1e-9);
            std::cout << "First step maximum rim violation: " << gap << "\n";
        }
    }
    std::cout << "Max nodal speed and director rate errors: " << max_speed << ", " << max_rotation << "\n";
    EXPECT_LE(max_speed, 1e-12);
    EXPECT_LE(max_rotation, 1e-12);
}

TEST(FEATires, ANCFRigidTransport) {
    CheckRates<ANCFToroidalTire>();
}

TEST(FEATires, ReissnerRigidTransport) {
    CheckRates<ReissnerToroidalTire>();
}

// A reduced C3D10 with one pressure face and three constrained corners. Node 11
// belongs only to an unrelated named set, as permitted by the generic reader.
struct TestInput {
    const std::string path = testing::TempDir() + "chrono-solid-tire.inp";
    const std::string previous = GetVehicleDataPath();

    TestInput() {
        std::ofstream out(path);
        out << "*NODE\n1,0,0,0\n2,1,0,0\n3,0,1,0\n4,0,0,1\n5,.5,0,0\n6,.5,.5,0\n7,0,.5,0\n"
               "8,0,0,.5\n9,.5,0,.5\n10,0,.5,.5\n11,2,2,2\n"
               "*ELEMENT,TYPE=C3D10,ELSET=TEST\n1,1,2,3,4,5,6,7,8,9,10\n"
               "*NSET,NSET=BC_INT\n1,2,3,5,6\n*NSET,NSET=BC_CONN\n2,3,4,8,9,10\n"
               "*NSET,NSET=OTHER\n7,11\n";
    }

    ~TestInput() {
        SetVehicleDataPath(previous);
        std::remove(path.c_str());
    }
};

TEST(FEATires, GenericAbaqusKeepsNamedNodes) {
    TestInput file;
    auto material = chrono_types::make_shared<ChContinuumElastic>();
    for (bool discard : {true, false}) {
        auto mesh = chrono_types::make_shared<ChMesh>();
        std::map<std::string, std::vector<std::shared_ptr<ChNodeFEAbase>>> sets;
        ChMeshFileLoader::FromAbaqusFile(mesh, file.path.c_str(), material, sets, VNULL, ChMatrix33<>(1), discard);
        EXPECT_EQ(mesh->GetNumNodes(), 11);
        EXPECT_EQ(sets.at("OTHER").size(), 2);
        EXPECT_EQ(sets.at("BC_INT").size(), 5);
        EXPECT_EQ(sets.at("BC_CONN").size(), 6);
    }
}

void CheckSolid(Mount& mount, const rapidjson::Document& definition, bool coarse) {
    auto tire = chrono_types::make_shared<SolidFEATire>(definition);
    tire->EnableContact(false);
    static_cast<ChTire&>(*tire).Initialize(mount.wheel);
    auto mesh = tire->GetMesh();
    auto inner = tire->GetInternalNodes();
    auto rim = tire->GetConnectedNodes();
    EXPECT_EQ(mesh->GetNumElements(), coarse ? 11171 : 1);
    EXPECT_EQ(inner.size(), coarse ? 291 : 3);
    EXPECT_EQ(rim.size(), coarse ? 39 : 3);
    EXPECT_EQ(tire->GetLoadContainer()->GetNumLoads(), coarse ? 548 : 1);
    EXPECT_EQ(mount.system.GetLinks().size(), rim.size());
    ASSERT_EQ(mesh->GetNumNodes(), coarse ? 3548 : 4);
    std::unordered_set<ChNodeFEAbase*> supported;
    for (const auto& cell : mesh->GetElements()) {
        ASSERT_EQ(cell->GetNumNodes(), 4);
        for (unsigned int i = 0; i < 4; ++i)
            supported.insert(cell->GetNode(i).get());
    }
    EXPECT_EQ(supported.size(), mesh->GetNumNodes());
    for (const auto& n : inner)
        ASSERT_EQ(supported.count(n.get()), 1);
    for (const auto& n : rim)
        ASSERT_EQ(supported.count(n.get()), 1);
    for (const auto& link : mount.system.GetLinks()) {
        auto attachment = std::dynamic_pointer_cast<ChLinkNodeFrame>(link);
        ASSERT_TRUE(attachment);
        ASSERT_EQ(supported.count(attachment->GetConstrainedNode().get()), 1);
        EXPECT_EQ(attachment->GetConstrainedBodyFrame(), mount.spindle);
    }
    // With the spindle fixed and no gravity or contact, pressure is the sole applied load.
    mount.system.SetGravitationalAcceleration(VNULL);
    auto solver = chrono_types::make_shared<ChSolverMINRES>();
    solver->SetMaxIterations(200);
    solver->SetTolerance(1e-9);
    solver->EnableDiagonalPreconditioner(true);
    mount.system.SetSolver(solver);
    ASSERT_TRUE(mount.system.DoStepDynamics(1e-6, false));
    EXPECT_LT(solver->GetError(), 1e-7);
    double mass;
    ChVector3d center;
    ChMatrix33<> inertia;
    mesh->ComputeMassProperties(mass, center, inertia);
    EXPECT_GT(mass, 0.);
    double speed = 0;
    for (const auto& n : mesh->GetNodes()) {
        ASSERT_GT(n->m_TotalMass, 0.);
        auto velocity = std::dynamic_pointer_cast<ChNodeFEAxyz>(n)->GetPosDt();
        ASSERT_TRUE(std::isfinite(velocity.Length()));
        speed = std::max(speed, velocity.Length());
    }
    EXPECT_GT(speed, 0.);
    std::cout << "Solid tire mass, peak speed and solver error: " << mass << ", " << speed << ", "
              << solver->GetError() << "\n";
}

TEST(FEATires, ReducedTetrahedron) {
    Mount mount(LEFT, 0, false);
    rapidjson::Document definition;
    ReadFileJSON(GetVehicleDataFile("hmmwv/tire/HMMWV_SolidFEATire.json"), definition);
    TestInput file;
    definition["Abaqus Mesh Filename"].SetString(file.path.c_str(), definition.GetAllocator());
    SetVehicleDataPath("");
    CheckSolid(mount, definition, false);
}

TEST(FEATires, HMMWVCoarse) {
    Mount mount(LEFT, 0, false);
    rapidjson::Document definition;
    ReadFileJSON(GetVehicleDataFile("hmmwv/tire/HMMWV_SolidFEATire.json"), definition);
    CheckSolid(mount, definition, true);
}

}  // namespace
