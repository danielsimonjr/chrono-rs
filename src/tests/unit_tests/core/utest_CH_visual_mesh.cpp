// =============================================================================
// PROJECT CHRONO - http://projectchrono.org
//
// Use of this source code is governed by a BSD-style license that can be found
// in the LICENSE file at the top level of the distribution.
// =============================================================================

#include <gtest/gtest.h>

#include "chrono/assets/ChVisualMaterial.h"
#include "chrono/assets/ChVisualShapeTriangleMesh.h"

using namespace chrono;

TEST(VisualMesh, FailedLoadPreservesMeshAndMaterials) {
    auto mesh = chrono_types::make_shared<ChTriangleMeshConnected>();
    mesh->GetCoordsVertices() = {VNULL, VECT_X, VECT_Y};
    mesh->GetIndicesVertices() = {{0, 1, 2}};
    ChVisualShapeTriangleMesh shape(mesh);
    auto material = chrono_types::make_shared<ChVisualMaterial>();
    shape.AddMaterial(material);

    auto missing = ChTriangleMeshConnected::CreateFromWavefrontFile("missing-idler.obj", true, true);
    ASSERT_FALSE(missing);
    for (bool load_materials : {true, false}) {
        shape.SetMesh(missing, load_materials);
        ASSERT_EQ(shape.GetMesh(), mesh);
        EXPECT_EQ(shape.GetMesh()->GetIndicesVertices().size(), 1u);
        ASSERT_EQ(shape.GetMaterials().size(), 1u);
        EXPECT_EQ(shape.GetMaterial(0), material);
    }
}

TEST(VisualMesh, NullConstructorKeepsEmptyMesh) {
    ChVisualShapeTriangleMesh shape(nullptr);
    ASSERT_TRUE(shape.GetMesh());
    EXPECT_TRUE(shape.GetMesh()->GetCoordsVertices().empty());

    auto replacement = chrono_types::make_shared<ChTriangleMeshConnected>();
    shape.SetMesh(replacement);
    EXPECT_EQ(shape.GetMesh(), replacement);
}
