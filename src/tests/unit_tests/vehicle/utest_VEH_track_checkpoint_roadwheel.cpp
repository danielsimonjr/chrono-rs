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

#include <algorithm>
#include <cstdio>
#include <filesystem>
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

  protected:
    void SaveState(ChSystem*) override {}
    void SaveBodies(const std::vector<std::shared_ptr<ChBody>>& bodies) override {
        for (const auto& b : bodies) {
            saved_bodies.push_back(b.get());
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

}  // namespace

TEST(TrackCheckpointRoadWheel, RoadWheelsSavedAndLoadedOnce) {
    SetChronoDataPath(CH_TRACK_DATA);
    SetVehicleDataPath(std::string(CH_TRACK_DATA) + "vehicle/");

    ExposedTrackedVehicle vehicle(GetVehicleDataFile("M113/vehicle/M113_Vehicle_SinglePin.json"), ChContactMethod::SMC);
    vehicle.Initialize(ChCoordsys<>(VNULL, QUNIT));

    RecordingCheckpoint db;
    vehicle.SaveCheckpoint(db);
    vehicle.LoadCheckpoint(db);

    EXPECT_EQ(db.saved_bodies, db.loaded_bodies);

    for (VehicleSide side : {LEFT, RIGHT}) {
        auto track = vehicle.GetTrackAssembly(side);
        ASSERT_GT(track->GetNumTrackSuspensions(), 0u);
        for (size_t i = 0; i < track->GetNumTrackSuspensions(); ++i) {
            const ChBody* wheel = track->GetRoadWheel(i)->GetBody().get();
            const auto saved_count = std::count(db.saved_bodies.begin(), db.saved_bodies.end(), wheel);
            const auto loaded_count = std::count(db.loaded_bodies.begin(), db.loaded_bodies.end(), wheel);
            EXPECT_EQ(saved_count, 1) << "Side " << side << " road wheel " << i << " saved " << saved_count << " times";
            EXPECT_EQ(loaded_count, 1) << "Side " << side << " road wheel " << i << " loaded " << loaded_count
                                       << " times";
        }
    }
}

TEST(TrackCheckpointRoadWheel, ASCIICheckpointRoundTripRestoresRoadWheels) {
    SetChronoDataPath(CH_TRACK_DATA);
    SetVehicleDataPath(std::string(CH_TRACK_DATA) + "vehicle/");

    TrackedVehicle vehicle(GetVehicleDataFile("M113/vehicle/M113_Vehicle_SinglePin.json"), ChContactMethod::SMC);
    vehicle.Initialize(ChCoordsys<>(VNULL, QUNIT));

    std::unordered_map<const ChBody*, std::pair<ChVector3d, ChVector3d>> expected;
    for (VehicleSide side : {LEFT, RIGHT}) {
        auto track = vehicle.GetTrackAssembly(side);
        for (size_t i = 0; i < track->GetNumTrackSuspensions(); ++i) {
            auto wheel = track->GetRoadWheel(i)->GetBody();
            ChVector3d pos = wheel->GetPos() + ChVector3d(0.01 * (i + 1), 0.0, 0.005 * (side == LEFT ? 1 : -1));
            ChVector3d vel(0.2 * (i + 1), 0.0, -0.1 * (i + 1));
            wheel->SetPos(pos);
            wheel->SetPosDt(vel);
            expected[wheel.get()] = {pos, vel};
        }
    }

    const auto tmp = std::filesystem::temp_directory_path() / "utest_VEH_track_checkpoint_roadwheel.txt";
    vehicle.WriteCheckpoint(ChCheckpoint::Format::ASCII, tmp.string());

    for (VehicleSide side : {LEFT, RIGHT}) {
        auto track = vehicle.GetTrackAssembly(side);
        for (size_t i = 0; i < track->GetNumTrackSuspensions(); ++i) {
            auto wheel = track->GetRoadWheel(i)->GetBody();
            wheel->SetPos(ChVector3d(-42.0, -42.0, -42.0));
            wheel->SetPosDt(ChVector3d(-7.0, -7.0, -7.0));
        }
    }

    EXPECT_NO_THROW(vehicle.ReadCheckpoint(ChCheckpoint::Format::ASCII, tmp.string()));
    std::error_code ec;
    std::filesystem::remove(tmp, ec);

    for (VehicleSide side : {LEFT, RIGHT}) {
        auto track = vehicle.GetTrackAssembly(side);
        for (size_t i = 0; i < track->GetNumTrackSuspensions(); ++i) {
            auto wheel = track->GetRoadWheel(i)->GetBody();
            const auto& want = expected.at(wheel.get());
            EXPECT_NEAR(wheel->GetPos().x(), want.first.x(), 1e-12);
            EXPECT_NEAR(wheel->GetPos().y(), want.first.y(), 1e-12);
            EXPECT_NEAR(wheel->GetPos().z(), want.first.z(), 1e-12);
            EXPECT_NEAR(wheel->GetPosDt().x(), want.second.x(), 1e-12);
            EXPECT_NEAR(wheel->GetPosDt().y(), want.second.y(), 1e-12);
            EXPECT_NEAR(wheel->GetPosDt().z(), want.second.z(), 1e-12);
        }
    }
}
