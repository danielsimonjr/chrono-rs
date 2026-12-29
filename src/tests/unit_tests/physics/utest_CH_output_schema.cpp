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
// Check stable frame ordering and transactional rejection of a changed SERIES.
// =============================================================================

#include <algorithm>
#include <cstdio>
#include <fstream>
#include <map>
#include <sstream>
#include <stdexcept>

#include "gtest/gtest.h"

#include "chrono/fea/ChMesh.h"
#include "chrono/fea/ChNodeFEAxyzD.h"
#include "chrono/fea/ChNodeFEAxyzrot.h"
#include "chrono/input_output/ChOutputASCII.h"
#include "chrono/physics/ChLinkLock.h"
#include "chrono/physics/ChLinkMotorLinearPosition.h"
#include "chrono/physics/ChLinkMotorRotationSpeed.h"
#include "chrono/physics/ChLinkRevoluteTranslational.h"
#include "chrono/physics/ChLoadsBody.h"
#include "chrono/physics/ChMarker.h"
#include "chrono/physics/ChShaftsGear.h"
#include "chrono/physics/ChSystemNSC.h"

#ifdef CHRONO_HAS_HDF5
    #include <H5Cpp.h>
    #include "chrono/input_output/ChOutputHDF5.h"
#endif

using namespace chrono;

namespace {

using Components = ChAssembly::Components;
using Channels = std::vector<ChOutput::Channel>;
using Mode = ChOutput::Mode;

template <class Database>
struct Series : Database {
    Series() : Database(".", "utest_output", Mode::SERIES) {}

    void CheckUnallocated() const {
        EXPECT_FALSE(this->m_buf_allocated);
        EXPECT_TRUE(this->m_node_buf.empty());
        EXPECT_TRUE(this->m_channel_buf.empty());
        EXPECT_TRUE(this->m_body_buf.empty());
        EXPECT_TRUE(this->m_time.empty());
    }

    void Check(size_t samples) const {
        ASSERT_EQ(this->m_time.size(), samples);
        for (size_t i = 0; i < samples; ++i)
            EXPECT_EQ(this->m_time[i], i);
        for (const auto& channel : this->m_channel_buf) {
            ASSERT_EQ(channel.values.size(), samples);
            for (double v : channel.values)
                EXPECT_EQ(v, 5);
        }
        for (const auto& b : this->m_body_buf)
            for (auto* values : {&b.pos, &b.rot, &b.lin_vel, &b.ang_vel})
                EXPECT_EQ(values->size(), 3 * samples);
        for (const auto& s : this->m_shaft_buf)
            for (auto* values : {&s.pos, &s.vel})
                EXPECT_EQ(values->size(), samples);
        for (const auto& j : this->m_joint_buf)
            for (auto* values : {&j.force1, &j.force2, &j.torque1, &j.torque2})
                EXPECT_EQ(values->size(), 3 * samples);
        for (const auto& t : this->m_tsda_buf) {
            EXPECT_EQ(t.point1.size(), 3 * samples);
            EXPECT_EQ(t.point2.size(), 3 * samples);
            for (auto* values : {&t.len, &t.vel, &t.force})
                EXPECT_EQ(values->size(), samples);
        }
        for (const auto& r : this->m_rsda_buf)
            for (auto* values : {&r.ang, &r.vel, &r.torque})
                EXPECT_EQ(values->size(), samples);
        for (const auto& n : this->m_node_buf) {
            EXPECT_EQ(n.pos.size(), 3 * samples);
            EXPECT_EQ(n.lin_vel.size(), 3 * samples);
            EXPECT_EQ(n.rot.size(), n.has_rot ? 3 * samples : 0);
            EXPECT_EQ(n.ang_vel.size(), n.has_rot ? 3 * samples : 0);
            EXPECT_EQ(n.slope.size(), n.has_slope ? 3 * samples : 0);
        }
    }
};

template <class Database>
void CheckSeries() {
    {
        // Reproduce a changed live system and resume writing after undoing the edit.
        ChSystemNSC system;
        Series<Database> db;
        auto body = chrono_types::make_shared<ChBody>();
        auto extra = chrono_types::make_shared<ChBody>();
        body->SetName("body");
        system.AddBody(body);
        system.WriteOutput(0, db);
        system.SetChTime(1);
        system.AddBody(extra);
        EXPECT_THROW(system.WriteOutput(1, db), std::invalid_argument);
        system.RemoveBody(extra);
        system.WriteOutput(1, db);
        system.SetChTime(2);
        body->SetName("changed");
        EXPECT_THROW(system.WriteOutput(2, db), std::invalid_argument);
        body->SetName("body");
        system.WriteOutput(2, db);
        db.Check(3);
    }

    {
        Series<Database> db;
        Components nodes;
        auto mesh = chrono_types::make_shared<fea::ChMesh>();
        auto first = chrono_types::make_shared<fea::ChNodeFEAxyz>();
        mesh->AddNode(first);
        nodes.mesh_nodes = {{mesh, {first}, {first->GetIndex()}}};
        db.Write(0, 0, nodes);

        // ClearNodes restarts indices at one. A series must not retain the old
        // node or accept a new object with its index and coordinate layout.
        std::weak_ptr<fea::ChNodeFEAxyz> old = first;
        first.reset();
        mesh->ClearNodes();
        auto replacement = chrono_types::make_shared<fea::ChNodeFEAxyz>();
        mesh->AddNode(replacement);
        ASSERT_EQ(replacement->GetIndex(), nodes.mesh_nodes[0].node_ids[0]);
        nodes.mesh_nodes[0].nodes[0] = replacement;
        EXPECT_TRUE(old.expired());
        EXPECT_THROW(db.Write(1, -1, nodes), std::invalid_argument);
        db.Check(1);
    }

    Components set;
    set.bodies = {chrono_types::make_shared<ChBody>(), chrono_types::make_shared<ChBody>()};
    set.shafts = {chrono_types::make_shared<ChShaft>()};
    auto joint = chrono_types::make_shared<ChLinkLockRevolute>();
    joint->Initialize(set.bodies[0], set.bodies[1], ChFrame<>());
    set.joints = {joint};
    auto tsda = chrono_types::make_shared<ChLinkTSDA>();
    tsda->Initialize(set.bodies[0], set.bodies[1], false, VNULL, VECT_X);
    set.tsdas = {tsda};
    auto rsda = chrono_types::make_shared<ChLinkRSDA>();
    rsda->Initialize(set.bodies[0], set.bodies[1], ChFrame<>());
    set.rsdas = {rsda};
    auto mesh = chrono_types::make_shared<fea::ChMesh>();
    mesh->SetName("beam");
    auto n1 = chrono_types::make_shared<fea::ChNodeFEAxyzrot>();
    auto n2 = chrono_types::make_shared<fea::ChNodeFEAxyzD>();
    set.mesh_nodes = {{mesh, {n1, n2}, {7, 8}}};

    {
        Series<Database> db;
        db.Write(0, 0, Components{});
        EXPECT_THROW(db.Write(1, -1, set), std::invalid_argument);
        db.Write(1, 1, Components{});
        db.Check(2);
    }

    Series<Database> db;
    Channels channels = {{"stroke", "m", 5}};
    db.Write(0, 0, {&set}, channels);
    int samples = 1;
    auto reject = [&](const Components& bad, const Channels& changed) {
        EXPECT_THROW(db.Write(samples, -1, {&bad}, changed), std::invalid_argument);
        db.Check(samples);
        db.Write(samples, samples, {&set}, channels);
        db.Check(++samples);
    };
    auto resize = [&](auto member) {
        auto bad = set;
        (bad.*member).pop_back();
        reject(bad, channels);
        bad = set;
        (bad.*member).push_back((set.*member).front());
        reject(bad, channels);
    };
    resize(&Components::bodies);
    resize(&Components::shafts);
    resize(&Components::joints);
    resize(&Components::tsdas);
    resize(&Components::rsdas);
    resize(&Components::mesh_nodes);
    auto bad = set;
    std::swap(bad.bodies[0], bad.bodies[1]);
    reject(bad, channels);
    bad = set;
    bad.bodies[0] = chrono_types::make_shared<ChBody>();
    bad.bodies[0]->SetName(set.bodies[0]->GetName());
    reject(bad, channels);
    bad = set;
    bad.mesh_nodes[0].nodes[0] = n2;
    reject(bad, channels);
    bad.mesh_nodes[0].nodes[0] = chrono_types::make_shared<fea::ChNodeFEAxyzrot>();
    reject(bad, channels);
    bad = set;
    bad.mesh_nodes[0].node_ids[1]++;
    reject(bad, channels);
    bad.mesh_nodes[0].node_ids.clear();
    reject(bad, channels);
    bad = set;
    bad.mesh_nodes[0].mesh = chrono_types::make_shared<fea::ChMesh>();
    reject(bad, channels);
    bad.mesh_nodes[0].mesh->SetName("beam");
    reject(bad, channels);
    reject(set, {});
    reject(set, {{"stroke", "mm", 9}});
    reject(set, {{"other", "m", 9}});
}

TEST(OutputSchema, AsciiSeries) {
    CheckSeries<ChOutputASCII>();
    std::remove("utest_output.SERIES.txt");
}

TEST(OutputSchema, SelectedMarkerFrames) {
    auto body = chrono_types::make_shared<ChBody>();
    body->SetPos({1, 2, 3});
    body->SetPosDt({4, 5, 6});
    body->SetPosDt2({7, 8, 9});
    auto marker = chrono_types::make_shared<ChMarker>();
    marker->SetName("probe");
    body->AddMarker(marker);
    marker->UpdateState();

    Components set;
    set.markers.push_back(marker);
    std::ostringstream text;
    ChOutputASCII db(text, Mode::FRAMES);
    db.Write(1, 0.125, set);
    db.Write(2, 0.25, std::vector<const Components*>{&set, &set});
    std::string record = "Marker " + std::to_string(marker->GetIdentifier()) + " 'probe'\n";
    record += "  POS: 1  2  3\n  VEL: 4  5  6\n  ACC: 7  8  9\n";
    const std::string header = "=====================================\nTime: ";
    EXPECT_EQ(text.str(), header + "0.125\n" + record + header + "0.25\n" + record + record);
}

TEST(OutputSchema, RevoluteTranslationalReactions) {
    ChSystemNSC system;
    auto a = chrono_types::make_shared<ChBody>();
    auto b = chrono_types::make_shared<ChBody>();
    a->SetPos({-0.1, 0.3, 0.2});
    b->SetPos({1.2, -0.4, 0.6});
    a->SetRot(QuatFromAngleX(0.3));
    b->SetRot(QuatFromAngleZ(-0.8));
    system.AddBody(a);
    system.AddBody(b);

    const ChVector3d p(0.4, -0.5, 1.2);
    const auto q = QuatFromAngleY(0.4) * QuatFromAngleZ(-0.7);
    auto joint = chrono_types::make_shared<ChLinkRevoluteTranslational>();
    joint->Initialize(a, b, false, p, q.Rotate(VECT_Z), p + q.Rotate({1, 0.5, 0}), q.Rotate(VECT_X), q.Rotate(VECT_Y));
    std::shared_ptr<ChLink> link = joint;
    system.AddLink(link);
    system.Setup();
    system.Update(UpdateFlags::UPDATE_ALL);
    a->Variables().SetOffset(0);
    b->Variables().SetOffset(6);

    ChVectorDynamic<> L(4), residual(12), gathered(4);
    L << 2, -3, 5, -7;
    residual.setZero();
    link->IntLoadResidual_CqL(0, residual, L, 1);
    auto check = [&](double scale) {
        constexpr double tol = 1e-12;
        link->IntStateGatherReactions(0, gathered);
        EXPECT_NEAR((gathered - scale * L).norm(), 0, tol);

        // Cq^T L gives world forces and body-local moments about the mass centers.
        // Compare both reactions about the world origin, including the lever arms.
        const auto w1 = link->GetFrame1Abs().TransformWrenchLocalToParent(link->GetReaction1());
        const auto w2 = link->GetFrame2Abs().TransformWrenchLocalToParent(link->GetReaction2());
        auto compare = [&](const ChWrenchd& w, const ChBody& body, int i) {
            ChVector3d force(residual.segment<3>(i));
            ChVector3d torque(residual.segment<3>(i + 3));
            auto moment = body.GetRot().Rotate(torque) + Vcross(body.GetPos(), force);
            EXPECT_NEAR((w.force - scale * force).Length(), 0, tol);
            EXPECT_NEAR((w.torque - scale * moment).Length(), 0, tol);
        };
        compare(w1, *a, 0);
        compare(w2, *b, 6);
        EXPECT_NEAR((link->GetReaction1().force - scale * ChVector3d(7, 0, -5)).Length(), 0, tol);
        EXPECT_NEAR((w1.force + w2.force).Length(), 0, tol);
        EXPECT_NEAR((w1.torque + w2.torque).Length(), 0, tol);
    };

    link->IntStateScatterReactions(0, L);
    check(1);
    ChVectorDynamic<> zero = ChVectorDynamic<>::Zero(4);
    link->IntStateScatterReactions(0, zero);
    check(0);
    link->IntToDescriptor(0, ChStateDelta(), residual, 0, L, zero);
    link->ConstraintsFetch_react(2.5);
    check(2.5);
}

TEST(OutputSchema, AsciiAllowsSharedMeshNames) {
    Components a, b;
    for (auto* set : {&a, &b}) {
        auto mesh = chrono_types::make_shared<fea::ChMesh>();
        mesh->SetName("beam");
        set->mesh_nodes.push_back({mesh, {chrono_types::make_shared<fea::ChNodeFEAxyz>()}, {set == &a ? 7u : 8u}});
    }
    const std::vector<const Components*> sets{&a, &b};
    for (auto mode : {Mode::FRAMES, Mode::SERIES}) {
        std::ostringstream text;
        {
            ChOutputASCII db(text, mode);
            db.Write(0, 0, sets);
            db.Write(1, 1, sets);
        }
        for (auto id : {std::string("7"), std::string("8")}) {
            auto label = mode == Mode::FRAMES ? "FEA node " + id + " 'beam'" : "FEA node beam " + id;
            EXPECT_NE(text.str().find(label), std::string::npos);
        }
    }
}

#ifdef CHRONO_HAS_HDF5
TEST(OutputSchema, Hdf5Series) {
    CheckSeries<ChOutputHDF5>();
    std::remove("utest_output.SERIES.h5");
}

TEST(OutputSchema, Hdf5SeriesRejectsDuplicatePathsBeforeAllocation) {
    Components a, b;
    auto mesh = chrono_types::make_shared<fea::ChMesh>();
    mesh->SetName("beam");
    auto first = chrono_types::make_shared<fea::ChNodeFEAxyz>();
    auto second = chrono_types::make_shared<fea::ChNodeFEAxyz>();
    a.mesh_nodes.push_back({mesh, {first}, {7}});
    b.mesh_nodes.push_back({mesh, {first}, {7}});
    a.bodies.push_back(chrono_types::make_shared<ChBody>());
    a.bodies[0]->SetName("beam");
    b.shafts.push_back(chrono_types::make_shared<ChShaft>());
    b.shafts[0]->SetName("beam");
    const std::vector<const Components*> sets{&a, &b};
    const Channels channels{{"beam", "m", 5}};
    {
        Series<ChOutputHDF5> db;
        auto reject = [&](const Channels& input) {
            EXPECT_THROW(db.Write(0, -1, sets, input), std::invalid_argument);
            db.CheckUnallocated();
        };
        reject(channels);
        b.mesh_nodes[0].nodes[0] = second;
        reject(channels);
        b.mesh_nodes[0].node_ids[0] = 8;
        b.mesh_nodes[0].mesh = chrono_types::make_shared<fea::ChMesh>();
        b.mesh_nodes[0].mesh->SetName("beam");
        reject(channels);
        b.mesh_nodes[0].mesh = mesh;
        b.bodies.push_back(chrono_types::make_shared<ChBody>());
        b.bodies[0]->SetName("beam");
        reject(channels);
        b.bodies.clear();
        reject({{"beam", "m", 5}, {"beam", "mm", 1}});
        for (const auto& invalid : {std::string(), std::string("."), std::string("a/b"), std::string("a\0b", 3)})
            reject({{invalid, "m", 5}});

        // Reusing the label across categories and distinct nodes of one mesh is valid.
        db.Write(0, 0, sets, channels);
        b.mesh_nodes[0].node_ids[0] = 7;
        EXPECT_THROW(db.Write(1, -1, sets, channels), std::invalid_argument);
        db.Check(1);
        b.mesh_nodes[0].node_ids[0] = 8;
        db.Write(1, 1, sets, channels);
        db.Check(2);
    }
    {
        H5::H5File db("utest_output.SERIES.h5", H5F_ACC_RDONLY);
        for (const auto* path : {"/Bodies/beam/pos", "/FEA_Nodes/beam/node_7/pos", "/FEA_Nodes/beam/node_8/pos"})
            EXPECT_EQ(db.openDataSet(path).getSpace().getSimpleExtentNpoints(), 6);
        for (const auto* path : {"/Time/time", "/Channels/beam", "/Shafts/beam/pos"})
            EXPECT_EQ(db.openDataSet(path).getSpace().getSimpleExtentNpoints(), 2);
    }
    std::remove("utest_output.SERIES.h5");
}

// Read the IDs using HDF5 and inspect every unmodeled byte directly on disk.
void CheckRecords(H5::DataSet dataset, std::ifstream& file, const std::vector<int>& expected) {
    ASSERT_EQ(dataset.getSpace().getSimpleExtentNpoints(), expected.size());
    H5::CompType id_type(sizeof(int));
    id_type.insertMember("id", 0, H5::PredType::NATIVE_INT);
    std::vector<int> ids(expected.size());
    dataset.read(ids.data(), id_type);
    EXPECT_EQ(ids, expected);

    auto type = dataset.getCompType();
    std::vector<bool> gap(type.getSize(), true);
    for (int m = 0; m < type.getNmembers(); ++m) {
        const auto offset = type.getMemberOffset(m);
        const auto size = type.getMemberDataType(m).getSize();
        ASSERT_LE(offset + size, gap.size());
        std::fill_n(gap.begin() + offset, size, false);
    }
    file.seekg(H5Dget_offset(dataset.getId()));
    for (size_t i = 0; i < ids.size(); ++i) {
        for (bool unused : gap) {
            auto byte = file.get();
            ASSERT_NE(byte, EOF);
            if (unused)
                EXPECT_EQ(byte, 0);
        }
    }
}

TEST(OutputSchema, AmbiguousMeshNames) {
    Components a, b;
    auto mesh = chrono_types::make_shared<fea::ChMesh>();
    auto other = chrono_types::make_shared<fea::ChMesh>();
    mesh->SetName("beam");
    other->SetName("beam");
    a.mesh_nodes.push_back({mesh, {chrono_types::make_shared<fea::ChNodeFEAxyz>()}, {7}});
    b.mesh_nodes.push_back({other, {chrono_types::make_shared<fea::ChNodeFEAxyz>()}, {7}});
    {
        ChOutputHDF5 db(".", "utest_output", Mode::FRAMES);
        const std::vector<const Components*> sets{&a, &b};
        EXPECT_THROW(db.Write(0, -1, sets), std::invalid_argument);
        other->SetName("post");
        const Channels duplicate{{"x", "m", 1}, {"x", "m", 2}};
        EXPECT_THROW(db.Write(0, -1, sets, duplicate), std::invalid_argument);
        // The rejected frame must not have reserved its timestamp or created any dataset.
        db.Write(0, 0, sets);
    }
    {
        H5::H5File db("utest_output.FRAMES.h5", H5F_ACC_RDONLY);
        auto group = db.openGroup("/Frames/Frame_000000");
        std::ifstream file("utest_output.FRAMES.h5", std::ios::binary);
        for (auto name : {"FEA Mesh beam", "FEA Mesh post"})
            CheckRecords(group.openDataSet(name), file, {7});
    }
    std::remove("utest_output.FRAMES.h5");
}

TEST(OutputSchema, FrameSetsPreserveEveryRecord) {
    using Expected = std::map<std::string, std::vector<int>>;
    std::vector<Expected> frames;
    auto ground = chrono_types::make_shared<ChBody>();
    auto input = chrono_types::make_shared<ChShaft>();
    auto mesh = chrono_types::make_shared<fea::ChMesh>();
    mesh->SetName("beam");
    {
        ChOutputHDF5 db(".", "utest_output", Mode::FRAMES);
        for (auto sizes : std::vector<std::vector<int>>{{1, 2}, {2, 1}, {1, 1}, {0, 2, 0, 1}, {3}}) {
            Expected expected;
            std::vector<Components> sets(sizes.size());
            std::vector<const Components*> selection;
            for (size_t i = 0; i < sizes.size(); ++i) {
                auto& s = sets[i];
                selection.push_back(&s);
                for (int j = 0; j < sizes[i]; ++j) {
                    auto add = [&](auto& items, const char* name, auto obj) {
                        items.push_back(obj);
                        expected[name].push_back(obj->GetIdentifier());
                        return obj;
                    };
                    auto body = add(s.bodies, "Bodies", chrono_types::make_shared<ChBody>());
                    auto marker = add(s.markers, "Markers", chrono_types::make_shared<ChMarker>());
                    body->AddMarker(marker);
                    marker->UpdateState();
                    auto shaft = add(s.shafts, "Shafts", chrono_types::make_shared<ChShaft>());
                    auto joint = add(s.joints, "Joints", chrono_types::make_shared<ChLinkLockRevolute>());
                    joint->Initialize(ground, body, ChFrame<>());
                    auto gear = add(s.couples, "Couples", chrono_types::make_shared<ChShaftsGear>());
                    gear->Initialize(input, shaft);
                    auto lin = add(s.tsdas, "Lin Springs", chrono_types::make_shared<ChLinkTSDA>());
                    lin->Initialize(ground, body, false, VNULL, VECT_X);
                    auto rot = add(s.rsdas, "Rot Springs", chrono_types::make_shared<ChLinkRSDA>());
                    rot->Initialize(ground, body, ChFrame<>());
                    auto bushing = chrono_types::make_shared<ChLoadBodyBodyBushingSpherical>(ground, body, ChFrame<>(), VECT_X, VECT_X);
                    add(s.bushings, "Body-body Loads", bushing);
                    auto slider = add(s.lin_motors, "Lin Motors", chrono_types::make_shared<ChLinkMotorLinearPosition>());
                    slider->Initialize(body, ground, ChFrame<>());
                    auto wheel = add(s.rot_motors, "Rot Motors", chrono_types::make_shared<ChLinkMotorRotationSpeed>());
                    wheel->Initialize(body, ground, ChFrame<>());
                    auto node = chrono_types::make_shared<fea::ChNodeFEAxyz>();
                    auto id = static_cast<unsigned int>(body->GetIdentifier());
                    s.mesh_nodes.push_back({mesh, {node}, {id}});
                    expected["FEA Mesh beam"].push_back(id);
                }
            }
            int frame = static_cast<int>(frames.size());
            db.Write(frame, frame, selection);
            EXPECT_THROW(db.Write(frame, -1, selection), std::invalid_argument);
            frames.push_back(std::move(expected));
        }
    }
    {
        H5::H5File db("utest_output.FRAMES.h5", H5F_ACC_RDONLY);
        std::ifstream file("utest_output.FRAMES.h5", std::ios::binary);
        for (size_t i = 0; i < frames.size(); ++i) {
            auto group = db.openGroup("/Frames/Frame_00000" + std::to_string(i));
            double time;
            group.openAttribute("Timestamp").read(H5::PredType::NATIVE_DOUBLE, &time);
            EXPECT_EQ(time, i);
            for (const auto& dataset : frames[i]) {
                SCOPED_TRACE(dataset.first);
                CheckRecords(group.openDataSet(dataset.first), file, dataset.second);
            }
        }
    }
    std::remove("utest_output.FRAMES.h5");
}
#endif

}  // namespace
