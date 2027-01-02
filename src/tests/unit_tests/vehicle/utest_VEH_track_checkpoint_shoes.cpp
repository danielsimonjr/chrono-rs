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

#include <string>
#include <unordered_map>
#include <vector>

#include "gtest/gtest.h"
#include "chrono/core/ChDataPath.h"
#include "chrono/input_output/ChCheckpoint.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/tracked_vehicle/vehicle/TrackedVehicle.h"

using namespace chrono;
using namespace chrono::vehicle;

namespace {

struct BodyState {
    ChVector3d pos;
    ChVector3d vel;
};

class ExposedTrackedVehicle : public TrackedVehicle {
  public:
    using TrackedVehicle::LoadCheckpoint;
    using TrackedVehicle::SaveCheckpoint;
    using TrackedVehicle::TrackedVehicle;
};

class RecordingCheckpoint : public ChCheckpoint {
  public:
    RecordingCheckpoint() : ChCheckpoint(Type::COMPONENT) {}

    void Initialize() override {}
    void ReadFile(const std::string&) override {}
    void WriteFile(const std::string&) override {}

    std::vector<const ChBody*> saved_bodies;
    std::vector<const ChBody*> loaded_bodies;
    std::unordered_map<const ChBody*, BodyState> snapshots;

  protected:
    void SaveState(ChSystem*) override {}
    void SaveBodies(const std::vector<std::shared_ptr<ChBody>>& bodies) override {
        for (const auto& b : bodies) {
            saved_bodies.push_back(b.get());
            snapshots[b.get()] = BodyState{b->GetPos(), b->GetPosDt()};
        }
    }
    void SaveShafts(const std::vector<std::shared_ptr<ChShaft>>&) override {}
    void SaveJoints(const std::vector<std::shared_ptr<ChLink>>&) override {}
    void SaveCouples(const std::vector<std::shared_ptr<ChShaftsCouple>>&) override {}
    void SaveLinSprings(const std::vector<std::shared_ptr<ChLinkTSDA>>&) override {}
    void SaveRotSprings(const std::vector<std::shared_ptr<ChLinkRSDA>>&) override {}
    void SaveBodyBodyLoads(const std::vector<std::shared_ptr<ChLoadBodyBody>>&) override {}
    void SaveLinMotors(const std::vector<std::shared_ptr<ChLinkMotorLinear>>&) override {}
    void SaveRotMotors(const std::vector<std::shared_ptr<ChLinkMotorRotation>>&) override {}
    void SaveItems(const std::vector<std::shared_ptr<ChPhysicsItem>>&) override {}
    void SaveDouble(double) override {}
    void SaveInteger(int) override {}
    void SaveVector(const std::vector<double>&) override {}
    void SaveChVector3(const ChVector3d&) override {}
    void SaveChQuaternion(const ChQuaterniond&) override {}

    void LoadState(ChSystem*) override {}
    void LoadBodies(std::vector<std::shared_ptr<ChBody>>& bodies) override {
        for (auto& b : bodies) {
            loaded_bodies.push_back(b.get());
            auto it = snapshots.find(b.get());
            if (it != snapshots.end()) {
                b->SetPos(it->second.pos);
                b->SetPosDt(it->second.vel);
            }
        }
    }
    void LoadShafts(std::vector<std::shared_ptr<ChShaft>>&) override {}
    void LoadJoints(std::vector<std::shared_ptr<ChLink>>&) override {}
    void LoadCouples(std::vector<std::shared_ptr<ChShaftsCouple>>&) override {}
    void LoadLinSprings(std::vector<std::shared_ptr<ChLinkTSDA>>&) override {}
    void LoadRotSprings(std::vector<std::shared_ptr<ChLinkRSDA>>&) override {}
    void LoadBodyBodyLoads(std::vector<std::shared_ptr<ChLoadBodyBody>>&) override {}
    void LoadLinMotors(std::vector<std::shared_ptr<ChLinkMotorLinear>>&) override {}
    void LoadRotMotors(std::vector<std::shared_ptr<ChLinkMotorRotation>>&) override {}
    void LoadItems(std::vector<std::shared_ptr<ChPhysicsItem>>&) override {}
    void LoadDouble(double&) override {}
    void LoadInteger(int&) override {}
    void LoadVector(std::vector<double>&) override {}
    void LoadChVector3(ChVector3d&) override {}
    void LoadChQuaternion(ChQuaterniond&) override {}
};

void CheckTrackShoesCheckpointed(const std::string& json_rel) {
    SetChronoDataPath(CH_TRACK_DATA);
    SetVehicleDataPath(std::string(CH_TRACK_DATA) + "vehicle/");

    ExposedTrackedVehicle vehicle(GetVehicleDataFile(json_rel), ChContactMethod::SMC);
    vehicle.Initialize(ChCoordsys<>(VNULL, QUNIT));

    std::unordered_map<const ChBody*, BodyState> expected;
    for (VehicleSide side : {LEFT, RIGHT}) {
        auto track = vehicle.GetTrackAssembly(side);
        const size_t n = track->GetNumTrackShoes();
        ASSERT_GT(n, 2u);
        for (size_t i = 0; i < n; ++i) {
            auto body = track->GetTrackShoe(i)->GetShoeBody();
            ChVector3d pos = body->GetPos() + ChVector3d(0.01 * i, 0.002 * (side == LEFT ? 1 : -1), 0.003 * i);
            ChVector3d vel(0.1 * i + 0.5, -0.02 * i, 0.03 * i);
            body->SetPos(pos);
            body->SetPosDt(vel);
            expected[body.get()] = BodyState{pos, vel};
        }
    }

    RecordingCheckpoint db;
    vehicle.SaveCheckpoint(db);

    for (VehicleSide side : {LEFT, RIGHT}) {
        auto track = vehicle.GetTrackAssembly(side);
        const size_t n = track->GetNumTrackShoes();
        std::unordered_map<const ChBody*, size_t> shoe_index;
        for (size_t i = 0; i < n; ++i) {
            shoe_index[track->GetTrackShoe(i)->GetShoeBody().get()] = i;
        }
        std::vector<size_t> saved_order;
        for (const ChBody* b : db.saved_bodies) {
            auto it = shoe_index.find(b);
            if (it != shoe_index.end()) {
                saved_order.push_back(it->second);
            }
        }
        ASSERT_EQ(saved_order.size(), n);
        for (size_t i = 0; i < n; ++i) {
            EXPECT_EQ(saved_order[i], i) << "SaveCheckpoint shoe index mismatch on side " << side << " at i=" << i;
        }
    }

    // Perturb every shoe state before loading.
    for (VehicleSide side : {LEFT, RIGHT}) {
        auto track = vehicle.GetTrackAssembly(side);
        for (size_t i = 0; i < track->GetNumTrackShoes(); ++i) {
            auto body = track->GetTrackShoe(i)->GetShoeBody();
            body->SetPos(ChVector3d(-99.0, -99.0, -99.0));
            body->SetPosDt(ChVector3d(-50.0, -50.0, -50.0));
        }
    }

    vehicle.LoadCheckpoint(db);

    for (VehicleSide side : {LEFT, RIGHT}) {
        auto track = vehicle.GetTrackAssembly(side);
        const size_t n = track->GetNumTrackShoes();
        std::unordered_map<const ChBody*, size_t> shoe_index;
        for (size_t i = 0; i < n; ++i) {
            shoe_index[track->GetTrackShoe(i)->GetShoeBody().get()] = i;
        }
        std::vector<size_t> loaded_order;
        for (const ChBody* b : db.loaded_bodies) {
            auto it = shoe_index.find(b);
            if (it != shoe_index.end()) {
                loaded_order.push_back(it->second);
            }
        }
        ASSERT_EQ(loaded_order.size(), n);
        for (size_t i = 0; i < n; ++i) {
            EXPECT_EQ(loaded_order[i], i) << "LoadCheckpoint shoe index mismatch on side " << side << " at i=" << i;
            auto body = track->GetTrackShoe(i)->GetShoeBody();
            const BodyState& want = expected.at(body.get());
            EXPECT_DOUBLE_EQ(body->GetPos().x(), want.pos.x());
            EXPECT_DOUBLE_EQ(body->GetPos().y(), want.pos.y());
            EXPECT_DOUBLE_EQ(body->GetPos().z(), want.pos.z());
            EXPECT_DOUBLE_EQ(body->GetPosDt().x(), want.vel.x());
            EXPECT_DOUBLE_EQ(body->GetPosDt().y(), want.vel.y());
            EXPECT_DOUBLE_EQ(body->GetPosDt().z(), want.vel.z());
        }
    }
}

}  // namespace

TEST(TrackCheckpointShoes, SinglePinSavesAndLoadsEveryShoe) {
    CheckTrackShoesCheckpointed("M113/vehicle/M113_Vehicle_SinglePin.json");
}

TEST(TrackCheckpointShoes, DoublePinSavesAndLoadsEveryShoe) {
    CheckTrackShoesCheckpointed("M113/vehicle/M113_Vehicle_DoublePin.json");
}
