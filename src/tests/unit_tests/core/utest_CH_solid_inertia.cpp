// =============================================================================
// PROJECT CHRONO - http://projectchrono.org
//
// Use of this source code is governed by a BSD-style license that can be found
// in the LICENSE file at the top level of the distribution.
// =============================================================================

#include <gtest/gtest.h>

#include "chrono/geometry/ChCapsule.h"
#include "chrono/geometry/ChEllipsoid.h"
#include "chrono/geometry/ChSphere.h"

using namespace chrono;

namespace {
void CheckDiagonal(const ChMatrix33<>& tensor, const ChVector3d& principal) {
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            EXPECT_NEAR(tensor(i, j), i == j ? principal[i] : 0.0, 1e-12);
}
}  // namespace

TEST(SolidInertia, EllipsoidFullAxes) {
    const ChEllipsoid e(2, 4, 6);
    const ChVolume& geometry = e;
    const ChVector3d expected(2.6, 2, 1);
    CheckDiagonal(geometry.GetGyration(), expected);
    CheckDiagonal(ChEllipsoid::CalcGyration(e.GetAxes()), expected);
    CheckDiagonal(ChEllipsoid(ChVector3d(6, 2, 4)).GetGyration(), ChVector3d(1, 2.6, 2));
    CheckDiagonal(ChEllipsoid(2 * e.GetAxes()).GetGyration(), 4 * expected);
    CheckDiagonal(ChEllipsoid(2, 2, 2).GetGyration(), ChSphere(1).GetGyration().diagonal());
}

TEST(SolidInertia, CapsuleHemisphereMoments) {
    // Integrate both end caps about the middle of the cylinder. The
    // cross term uses the hemisphere's mean distance 3r/8 from its base.
    for (double h : {0.0, 1e-10, 0.03, 2.0, 4.0}) {
        const double cylinder = h;
        const double caps = 4.0 / 3.0;
        const double transverse =
            (cylinder * (3 + h * h) / 12 + caps * (0.4 + h * h / 4 + 3 * h / 8)) / (cylinder + caps);
        const double axial = (cylinder / 2 + caps * 0.4) / (cylinder + caps);
        const ChVector3d expected(transverse, transverse, axial);
        CheckDiagonal(ChCapsule(1, h).GetGyration(), expected);
        CheckDiagonal(ChCapsule::CalcGyration(2, 2 * h), 4 * expected);
    }
}
