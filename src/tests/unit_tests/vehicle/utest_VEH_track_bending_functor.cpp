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

#include "gtest/gtest.h"
#include "chrono/core/ChDataPath.h"
#include "chrono/physics/ChLinkRSDA.h"
#include "chrono_vehicle/tracked_vehicle/track_assembly/ChTrackAssemblySegmented.h"

using namespace chrono;
using namespace chrono::vehicle;

namespace {

struct ExposedBending : public ChTrackAssemblySegmented {
    using ChTrackAssemblySegmented::TrackBendingFunctor;
};

}  // namespace

TEST(TrackBendingFunctor, WrapsNegativeAnglesSymmetrically) {
    const double k = 250.0;
    const double c = 12.5;
    const double preload = 15.0;
    ExposedBending::TrackBendingFunctor functor(k, c, preload);
    ChLinkRSDA dummy_link;

    // Angles below -pi must wrap by +2*pi (into [-pi, pi]).
    for (double angle : {-4.0, -CH_PI - 0.25, -CH_2PI + 0.3}) {
        const double vel = 1.2;
        const double wrapped = angle + CH_2PI;
        const double expected = preload - k * wrapped - c * vel;
        EXPECT_NEAR(functor.evaluate(0.0, 0.0, angle, vel, dummy_link), expected, 1e-12) << "angle=" << angle;
    }

    // Angles above +pi wrap by -2*pi.
    for (double angle : {4.0, CH_PI + 0.25, CH_2PI - 0.3}) {
        const double vel = -0.8;
        const double wrapped = angle - CH_2PI;
        const double expected = preload - k * wrapped - c * vel;
        EXPECT_NEAR(functor.evaluate(0.0, 0.0, angle, vel, dummy_link), expected, 1e-12) << "angle=" << angle;
    }

    // In-range angles are left unchanged and odd-symmetric when preload = 0, vel = 0.
    ExposedBending::TrackBendingFunctor symmetric(k, 0.0, 0.0);
    EXPECT_NEAR(symmetric.evaluate(0.0, 0.0, -4.0, 0.0, dummy_link),
                -symmetric.evaluate(0.0, 0.0, 4.0, 0.0, dummy_link), 1e-12);
    EXPECT_NEAR(symmetric.evaluate(0.0, 0.0, 0.75, 0.0, dummy_link), -k * 0.75, 1e-12);
}
