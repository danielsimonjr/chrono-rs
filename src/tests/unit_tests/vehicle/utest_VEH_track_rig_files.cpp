// =============================================================================
// PROJECT CHRONO - http://projectchrono.org
//
// Use of this source code is governed by a BSD-style license that can be found
// in the LICENSE file at the top level of the distribution.
// =============================================================================

#include <gtest/gtest.h>

#include <memory>
#include <stdexcept>
#include <string>

#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/tracked_vehicle/test_rig/ChTrackTestRig.h"
#include "chrono_vehicle/utils/ChVehicleUtilsJSON.h"

using namespace chrono;
using namespace chrono::vehicle;

namespace {

std::string AssemblyPath(const std::string& type) {
    SetVehicleDataPath(std::string(CH_TRACK_DATA) + "vehicle/");
    return GetVehicleDataFile("M113/track_assembly/M113_TrackAssembly" + type + "_Left.json");
}

void CheckAssembly(const ChTrackTestRig& rig, size_t shoes) {
    auto track = rig.GetTrackAssembly();
    ASSERT_NE(track, nullptr);
    EXPECT_EQ(track->GetNumTrackShoes(), shoes);
    EXPECT_EQ(track->GetNumTrackSuspensions(), 5u);
}

}  // namespace

TEST(TrackRigFiles, BandBushingMatchesAssemblyConstructor) {
    auto path = AssemblyPath("BandBushing");
    for (bool control : {false, true}) {
        SCOPED_TRACE(control);
        CheckAssembly(ChTrackTestRig(path, true, ChContactMethod::NSC, control), 105);
        CheckAssembly(ChTrackTestRig(ReadTrackAssemblyJSON(path), true, ChContactMethod::NSC, control), 105);
    }
}

TEST(TrackRigFiles, PinTemplatesAndOptionalShoes) {
    CheckAssembly(ChTrackTestRig(AssemblyPath("SinglePin")), 63);
    CheckAssembly(ChTrackTestRig(AssemblyPath("DoublePin")), 63);
    CheckAssembly(ChTrackTestRig(AssemblyPath("BandBushing"), false), 0);
}

TEST(TrackRigFiles, RejectsMissingAssembly) {
    EXPECT_THROW(ChTrackTestRig(AssemblyPath("Missing")), std::runtime_error);
    EXPECT_THROW(ChTrackTestRig(std::shared_ptr<ChTrackAssembly>{}), std::invalid_argument);
}
