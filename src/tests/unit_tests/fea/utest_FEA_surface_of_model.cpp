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
#include <array>
#include <set>

#include "gtest/gtest.h"

#include "chrono/fea/multiphysics/ChFEModelThermal.h"
#include "chrono/fea/multiphysics/ChFieldElementTetrahedron4.h"
#include "chrono/fea/multiphysics/ChNodeFEAfieldXYZ.h"
#include "chrono/fea/multiphysics/ChSurfaceOfModel.h"

using namespace chrono;
using namespace chrono::fea;

namespace {

using TriKey = std::array<ChNodeFEAbase*, 3>;

TriKey MakeTriKey(const std::shared_ptr<ChFieldElementSurface>& face) {
    TriKey key = {face->GetNode(0).get(), face->GetNode(1).get(), face->GetNode(2).get()};
    std::sort(key.begin(), key.end());
    return key;
}

TEST(SurfaceOfModel, SingleTetrahedronReturnsAllFourBoundaryFaces) {
    auto field = chrono_types::make_shared<ChFieldTemperature>();
    auto model = chrono_types::make_shared<ChFEModelThermal>(field);

    auto n0 = chrono_types::make_shared<ChNodeFEAfieldXYZ>(ChVector3d(0, 0, 0));
    auto n1 = chrono_types::make_shared<ChNodeFEAfieldXYZ>(ChVector3d(1, 0, 0));
    auto n2 = chrono_types::make_shared<ChNodeFEAfieldXYZ>(ChVector3d(0, 1, 0));
    auto n3 = chrono_types::make_shared<ChNodeFEAfieldXYZ>(ChVector3d(0, 0, 1));
    for (const auto& n : {n0, n1, n2, n3})
        field->AddNode(n);

    auto tet = chrono_types::make_shared<ChFieldElementTetrahedron4>();
    tet->SetNodes(n0, n1, n2, n3);
    model->AddElement(tet);

    ChSurfaceOfModel surface(model.get());
    surface.AddFacesFromBoundary();

    ASSERT_EQ(surface.GetFaces().size(), 4u);
    std::set<TriKey> unique_faces;
    for (const auto& face : surface.GetFaces()) {
        ASSERT_EQ(face->GetNumNodes(), 3u);
        unique_faces.insert(MakeTriKey(face));
    }
    EXPECT_EQ(unique_faces.size(), 4u);
}

TEST(SurfaceOfModel, TwoAdjacentTetrahedraExcludeSharedInteriorFace) {
    auto field = chrono_types::make_shared<ChFieldTemperature>();
    auto model = chrono_types::make_shared<ChFEModelThermal>(field);

    auto n0 = chrono_types::make_shared<ChNodeFEAfieldXYZ>(ChVector3d(0, 0, 0));
    auto n1 = chrono_types::make_shared<ChNodeFEAfieldXYZ>(ChVector3d(1, 0, 0));
    auto n2 = chrono_types::make_shared<ChNodeFEAfieldXYZ>(ChVector3d(0, 1, 0));
    auto n3 = chrono_types::make_shared<ChNodeFEAfieldXYZ>(ChVector3d(0, 0, 1));
    auto n4 = chrono_types::make_shared<ChNodeFEAfieldXYZ>(ChVector3d(0, 0, -1));
    for (const auto& n : {n0, n1, n2, n4, n3})
        field->AddNode(n);

    auto tet1 = chrono_types::make_shared<ChFieldElementTetrahedron4>();
    tet1->SetNodes(n0, n1, n2, n3);
    auto tet2 = chrono_types::make_shared<ChFieldElementTetrahedron4>();
    tet2->SetNodes(n0, n2, n1, n4);
    model->AddElement(tet1);
    model->AddElement(tet2);

    ChSurfaceOfModel surface(model.get());
    surface.AddFacesFromBoundary();

    ASSERT_EQ(surface.GetFaces().size(), 6u);

    TriKey shared_face = {n0.get(), n1.get(), n2.get()};
    std::sort(shared_face.begin(), shared_face.end());
    std::set<TriKey> unique_faces;
    for (const auto& face : surface.GetFaces()) {
        TriKey key = MakeTriKey(face);
        EXPECT_NE(key, shared_face);
        unique_faces.insert(key);
    }
    EXPECT_EQ(unique_faces.size(), 6u);
}

}  // namespace
