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

#include "chrono/fea/multiphysics/ChMaterial3DStressViscoLinear.h"
#include "chrono/fea/multiphysics/ChMaterial3DStressViscoNewton.h"

using namespace chrono;
using namespace chrono::fea;

namespace {

TEST(ViscoTangentModulus, ViscoLinearHandlesNullDAndComputesValidD) {
    ChMaterial3DStressViscoLinear mat;
    mat.SetVolumetricDamping(12.0);
    mat.SetDeviatoricDamping(5.0);

    ChMatrixNM<double, 6, 6> C;
    C.setConstant(42.0);
    ChMatrix33d F = ChMatrix33d::Identity();

    mat.ComputeTangentModulus(C, nullptr, F, nullptr, nullptr, nullptr);
    EXPECT_DOUBLE_EQ(C.norm(), 0.0);

    ChMatrixNM<double, 6, 6> D;
    D.setConstant(-1.0);
    C.setConstant(99.0);
    mat.ComputeTangentModulus(C, &D, F, nullptr, nullptr, nullptr);
    EXPECT_DOUBLE_EQ(C.norm(), 0.0);
    EXPECT_DOUBLE_EQ(D(0, 0), 22.0);
    EXPECT_DOUBLE_EQ(D(0, 1), 12.0);
    EXPECT_DOUBLE_EQ(D(3, 3), 5.0);
}

TEST(ViscoTangentModulus, ViscoNewtonHandlesNullDAndComputesValidD) {
    ChMaterial3DStressViscoNewton mat;
    mat.SetVolumetricDamping(12.0);
    mat.SetDeviatoricDamping(5.0);

    ChMatrixNM<double, 6, 6> C;
    C.setConstant(42.0);
    ChMatrix33d F = ChMatrix33d::Identity();

    mat.ComputeTangentModulus(C, nullptr, F, nullptr, nullptr, nullptr);
    EXPECT_DOUBLE_EQ(C.norm(), 0.0);

    ChMatrixNM<double, 6, 6> D;
    D.setConstant(-1.0);
    C.setConstant(99.0);
    mat.ComputeTangentModulus(C, &D, F, nullptr, nullptr, nullptr);
    EXPECT_DOUBLE_EQ(C.norm(), 0.0);
    EXPECT_NEAR(D(0, 0), 22.0, 1e-12);
    EXPECT_NEAR(D(0, 1), 12.0, 1e-12);
    EXPECT_NEAR(D(3, 3), 5.0, 1e-12);
}

}  // namespace
