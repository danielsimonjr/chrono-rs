// =============================================================================
// PROJECT CHRONO - http://projectchrono.org
//
// Use of this source code is governed by a BSD-style license that can be found
// in the LICENSE file at the top level of the distribution.
// =============================================================================

#include <gtest/gtest.h>

#include "chrono/ChConfig.h"
#include "chrono/collision/ChCollisionModel.h"
#include "chrono/physics/ChBody.h"
#include "chrono_vehicle/tracked_vehicle/track_shoe/TrackShoeBandBushing.h"
#ifdef CHRONO_FEA
    #include "chrono_vehicle/tracked_vehicle/track_shoe/TrackShoeBandANCF.h"
#endif

using namespace chrono;
using namespace chrono::vehicle;

namespace {

void CheckPad(const ChTrackShoe& shoe) {
    auto geometry = shoe.GetGroundContactGeometry();
    ASSERT_TRUE(geometry.HasCollision());
    ASSERT_EQ(geometry.materials.size(), 1u);
    EXPECT_FLOAT_EQ(geometry.materials[0].mu, 0.8f);
    EXPECT_FLOAT_EQ(geometry.materials[0].cr, 0.75f);
    ASSERT_EQ(geometry.coll_boxes.size(), 1u);
    const auto& box = geometry.coll_boxes.front();
    EXPECT_EQ(box.matID, 0);
    EXPECT_EQ(box.rot, QUNIT);
    EXPECT_EQ(box.dims, ChVector3d(0.075296, 0.3175, 0.016328));
    EXPECT_EQ(box.pos.x(), 0);
    EXPECT_EQ(box.pos.y(), 0);
    EXPECT_NEAR(box.pos.z(), -0.01794, 1e-15);
    for (auto method : {ChContactMethod::NSC, ChContactMethod::SMC}) {
        auto proxy = chrono_types::make_shared<ChBody>();
        geometry.CreateCollisionShapes(proxy, 1, method);
        ASSERT_TRUE(proxy->GetCollisionModel());
        EXPECT_EQ(proxy->GetCollisionModel()->GetFamily(), 1);
        EXPECT_EQ(proxy->GetCollisionModel()->GetNumShapes(), 1u);
    }
}

}  // namespace

TEST(BandGroundGeometry, BushingPad) {
    TrackShoeBandBushing shoe{std::string(CH_TRACK_DATA "M113/track_shoe/M113_TrackShoeBandBushing.json")};
    CheckPad(shoe);
}

#ifdef CHRONO_FEA
TEST(BandGroundGeometry, AncfPad) {
    TrackShoeBandANCF shoe{std::string(CH_TRACK_DATA "M113/track_shoe/M113_TrackShoeBandANCF.json")};
    CheckPad(shoe);
}
#endif
