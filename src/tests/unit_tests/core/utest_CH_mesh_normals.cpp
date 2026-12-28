// =============================================================================
// PROJECT CHRONO - http://projectchrono.org
//
// Use of this source code is governed by a BSD-style license that can be found
// in the LICENSE file at the top level of the distribution.
// =============================================================================

#include <gtest/gtest.h>
#include <vector>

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

TEST(MeshNormals, AverageUsesOnlyCurrentFaces) {
    ChTriangleMeshConnected mesh;
    mesh.GetCoordsVertices() = {VNULL, VECT_X, VECT_Y, VECT_Z};
    mesh.GetIndicesVertices() = {{0, 1, 2}};

    // Copy by value because each getter can overwrite the previous scratch buffer.
    const auto first = mesh.GetAverageNormals();
    EXPECT_EQ(first, (std::vector<ChVector3d>{VECT_Z, VECT_Z, VECT_Z, VNULL}));
    EXPECT_EQ(mesh.GetAverageNormals(), first);
    mesh.GetFaceNormals();
    EXPECT_EQ(mesh.GetAverageNormals(), first);
    mesh.GetFaceVertices();
    EXPECT_EQ(mesh.GetAverageNormals(), first);

    mesh.GetCoordsVertices()[2] = VECT_Z;
    const auto moved = mesh.GetAverageNormals();
    EXPECT_EQ(moved, (std::vector<ChVector3d>{-VECT_Y, -VECT_Y, -VECT_Y, VNULL}));
    ChTriangleMeshConnected fresh(mesh);
    EXPECT_EQ(moved, fresh.GetAverageNormals());
}

TEST(MeshNormals, AverageWeightsUnequalAreasEqually) {
    ChTriangleMeshConnected mesh;
    mesh.GetCoordsVertices() = {VNULL, VECT_X, VECT_Y, 4.0 * VECT_Z};
    mesh.GetIndicesVertices() = {{0, 1, 2}, {0, 3, 1}};
    const auto mean = (VECT_Y + VECT_Z) / 2;
    const auto normals = mesh.GetAverageNormals();
    EXPECT_EQ(normals, (std::vector<ChVector3d>{mean, mean, VECT_Z, VECT_Y}));
}
