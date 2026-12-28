// =============================================================================
// PROJECT CHRONO - http://projectchrono.org
//
// Use of this source code is governed by a BSD-style license that can be found
// in the LICENSE file at the top level of the distribution.
// =============================================================================

#include <gtest/gtest.h>

#include "chrono/geometry/ChTriangleMeshConnected.h"

using namespace chrono;

TEST(MeshNormals, AffineTransform) {
    for (double sx : {2., -2., 1., 0.}) {
        ChTriangleMeshConnected mesh;
        mesh.GetCoordsVertices() = {VNULL, ChVector3d(1, 0, 1), VECT_Y};
        mesh.GetIndicesVertices() = {{0, 1, 2}};
        mesh.GetCoordsNormals() = {ChVector3d(-1, 0, 1).GetNormalized(), VNULL};
        mesh.GetIndicesNormals() = {{0, 0, 0}};
        ChMatrix33d matrix(1.0);
        matrix(0, 0) = sx;
        mesh.Transform(ChVector3d(1, 2, 3), matrix);
        const auto& v = mesh.GetCoordsVertices();
        const auto n = mesh.GetCoordsNormals()[0];
        const auto expected = ChVector3d(-1, 0, sx).GetNormalized() * (sx < 0 ? -1.0 : 1.0);
        EXPECT_NEAR((n - expected).Length(), 0., 1e-14);
        EXPECT_NEAR(Vdot(n, v[1] - v[0]), 0., 1e-14);
        EXPECT_NEAR(Vdot(n, v[2] - v[0]), 0., 1e-14);
        EXPECT_NEAR((mesh.GetCoordsNormals()[1] - VECT_X).Length(), 0., 1e-14);
    }
}
