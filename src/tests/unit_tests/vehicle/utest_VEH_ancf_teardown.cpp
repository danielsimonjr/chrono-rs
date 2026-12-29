// =============================================================================
// PROJECT CHRONO - http://projectchrono.org
//
// Use of this source code is governed by a BSD-style license that can be found
// in the LICENSE file at the top level of the distribution and at
// http://projectchrono.org/license-chrono.txt.
// =============================================================================

#include <stdexcept>
#include <string>

#include "gtest/gtest.h"

#include "chrono/fea/ChLinkNodeFrame.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono_vehicle/tracked_vehicle/track_assembly/TrackAssemblyBandANCF.h"
#include "chrono_vehicle/tracked_vehicle/track_shoe/TrackShoeBandANCF.h"

namespace chrono {
namespace vehicle {

namespace {

class TestBand : public ChTrackAssemblyBandANCF {
  public:
    TestBand() : ChTrackAssemblyBandANCF("test band", LEFT) {}

    void SetMesh(const std::shared_ptr<fea::ChMesh>& mesh) { m_track_mesh = mesh; }

    const ChVector3d GetSprocketLocation() const override { return VNULL; }
    const ChVector3d GetIdlerLocation() const override { return VNULL; }
    const ChVector3d GetRoadWhelAssemblyLocation(int) const override { return VNULL; }
    const ChVector3d GetRollerLocation(int) const override { return VNULL; }
    void CreateContactMaterial(ChContactMethod) override {}
};

TEST(ANCFTeardown, BeforeAssemblyOrConnection) {
    TestBand band;
    EXPECT_EQ(band.GetMesh(), nullptr);
    TrackShoeBandANCF shoe{std::string(CH_ANCF_SHOE_JSON)};
    EXPECT_EQ(shoe.GetShoeBody(), nullptr);
}

template <class Part>
void ExpectMissingFile(const std::string& filename) {
    try {
        Part part(filename);
        FAIL() << "Expected a JSON file error for " << filename;
    } catch (const std::runtime_error& error) {
        EXPECT_EQ(std::string(error.what()), "Could not open JSON file '" + filename + "'.");
    }
}

TEST(ANCFTeardown, PreserveConstructionErrors) {
    ExpectMissingFile<TrackAssemblyBandANCF>("missing-ancf-assembly.json");
    ExpectMissingFile<TrackShoeBandANCF>("missing-ancf-shoe.json");
}

TEST(ANCFTeardown, RemoveOnlyOwnedMesh) {
    ChSystemSMC system;
    auto other = chrono_types::make_shared<fea::ChMesh>();
    system.Add(other);
    for (bool detach : {false, true}) {
        auto mesh = chrono_types::make_shared<fea::ChMesh>();
        system.Add(mesh);
        {
            TestBand band;
            band.SetMesh(mesh);
            if (detach)
                system.Remove(mesh);
        }
        EXPECT_EQ(mesh->GetSystem(), nullptr);
        ASSERT_EQ(system.GetMeshes().size(), 1u);
        EXPECT_EQ(system.GetMeshes().front(), other);
    }
}

}  // namespace

// Seed the same constraints as Connect without requiring an assembled vehicle.
class ChTrackShoeBandANCFTest : public ::testing::Test {
  protected:
    static void AddConnection(ChTrackShoeBandANCF& shoe, const std::shared_ptr<ChLinkBase>& link) {
        shoe.m_connections.push_back(link);
    }
};

TEST_F(ChTrackShoeBandANCFTest, DetachedFirstConnectionDoesNotHideLiveLinks) {
    ChSystemSMC system;
    auto detached = chrono_types::make_shared<fea::ChLinkNodeFrame>();
    auto live = chrono_types::make_shared<fea::ChLinkNodeFrame>();
    auto other = chrono_types::make_shared<fea::ChLinkNodeFrame>();
    system.Add(detached);
    system.Add(live);
    system.Add(other);
    {
        TrackShoeBandANCF shoe{std::string(CH_ANCF_SHOE_JSON)};
        AddConnection(shoe, detached);
        AddConnection(shoe, nullptr);
        AddConnection(shoe, live);
        system.Remove(detached);
    }
    EXPECT_EQ(live->GetSystem(), nullptr);
    ASSERT_EQ(system.GetLinks().size(), 1u);
    EXPECT_EQ(system.GetLinks().front(), other);
}

}  // namespace vehicle
}  // namespace chrono
