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

#include <array>
#include <cmath>

#include "gtest/gtest.h"

#include "chrono/fea/ChLoaderPressure.h"
#include "chrono/fea/multiphysics/ChFieldElementLoadableSurface.h"
#include "chrono/fea/multiphysics/ChFieldElementTetrahedron4Face.h"
#include "chrono/fea/multiphysics/ChLoaderHeatFlux.h"

using namespace chrono;
using namespace chrono::fea;

namespace {

using Points = std::array<ChVector3d, 4>;

std::shared_ptr<ChFieldElementTetrahedron4> Tetrahedron(const Points& x) {
    auto tetra = chrono_types::make_shared<ChFieldElementTetrahedron4>();
    auto node = [&](int i) { return chrono_types::make_shared<ChNodeFEAfieldXYZ>(x[i]); };
    tetra->SetNodes(node(0), node(1), node(2), node(3));
    return tetra;
}

TEST(FieldPressure, FaceTangentsAndArea) {
    const Points unit = {VECT_X, VECT_Y, VECT_Z, VNULL};
    const Points skew = {ChVector3d(4, 1, 2), ChVector3d(2, 4, 1), ChVector3d(1, 2, 6), ChVector3d(2, 1, 2)};
    for (const auto& x : {unit, skew}) {
        auto tetra = Tetrahedron(x);
        for (int i = 0; i < 4; ++i) {
            SCOPED_TRACE(i);
            auto face = tetra->BuildFace(i, tetra);
            // The three remaining corners in order of the barycentric weights u, v, 1-u-v.
            std::array<ChVector3d, 3> corners;
            int k = 0;
            for (int n = 0; n < 4; ++n)
                if (n != i)
                    corners[k++] = x[n];
            const auto du = corners[0] - corners[2];
            const auto dv = corners[1] - corners[2];
            ChMatrix33d J;
            double det = face->ComputeJ(ChVector3d(0.3, 0.2, 0), J);
            EXPECT_NEAR((J.GetAxisX() - du).Length(), 0., 1e-14);
            EXPECT_NEAR((J.GetAxisY() - dv).Length(), 0., 1e-14);
            EXPECT_DOUBLE_EQ(J.GetAxisZ().Length(), 0.);
            EXPECT_NEAR(det, Vcross(du, dv).Length(), 1e-14);
            EXPECT_LT(Vdot(face->ComputeNormal(0.3, 0.2), x[i] - corners[2]), 0.);
        }
    }
}

TEST(FieldPressure, PressureAndHeatIntegrateOnTheObliqueFace) {
    auto tetra = Tetrahedron({VECT_X, VECT_Y, VECT_Z, VNULL});
    auto face = tetra->BuildFace(3, tetra);
    auto position = chrono_types::make_shared<ChFieldDisplacement3D>();
    auto temperature = chrono_types::make_shared<ChFieldTemperature>();
    for (int i = 0; i < 4; ++i) {
        auto node = tetra->GetNode(i);
        position->AddNode(node);
        temperature->AddNode(node);
    }
    ChLoaderPressure pressure(chrono_types::make_shared<ChFieldElementLoadableSurface>(face, position));
    ChLoaderHeatFlux heat(chrono_types::make_shared<ChFieldElementLoadableSurface>(face, temperature));
    pressure.SetPressure(2);
    heat.SetSurfaceHeatFlux(2);
    for (int order : {1, 3}) {
        pressure.SetIntegrationPoints(order);
        pressure.ComputeQ(nullptr, nullptr);
        ASSERT_EQ(pressure.Q.size(), 9);
        for (int i = 0; i < 9; ++i)
            EXPECT_NEAR(pressure.Q(i), -1. / 3., 1e-13);
        heat.SetIntegrationPoints(order);
        heat.ComputeQ(nullptr, nullptr);
        ASSERT_EQ(heat.Q.size(), 3);
        EXPECT_NEAR(heat.Q.sum(), std::sqrt(3.), 1e-13);
    }
}

}  // namespace
