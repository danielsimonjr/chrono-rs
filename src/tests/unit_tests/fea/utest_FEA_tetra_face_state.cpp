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

#include "chrono/fea/ChElementTetraCorot_4.h"
#include "chrono/fea/ChNodeFEAxyz.h"
#include "chrono/fea/ChTetrahedronFace.h"

using namespace chrono;
using namespace chrono::fea;

namespace {

TEST(TetrahedronFace, ComputeNFUsesPerturbedStateX) {
    auto n0 = chrono_types::make_shared<ChNodeFEAxyz>(ChVector3d(0, 0, 0));
    auto n1 = chrono_types::make_shared<ChNodeFEAxyz>(ChVector3d(1, 0, 0));
    auto n2 = chrono_types::make_shared<ChNodeFEAxyz>(ChVector3d(0, 1, 0));
    auto n3 = chrono_types::make_shared<ChNodeFEAxyz>(ChVector3d(0, 0, 1));

    auto elem = chrono_types::make_shared<ChElementTetraCorot_4>();
    elem->SetNodes(n0, n1, n2, n3);

    // Face 3 has nodes (0, 1, 2): right triangle of legs (1, 1) -> detJ = 2 * area = 1.0
    ChTetrahedronFace face(elem, 3);

    ChVectorDynamic<> F(3);
    F << 0.0, 0.0, 10.0;
    ChVectorDynamic<> Qi(9);
    double detJ_unperturbed = 0.0;
    face.ComputeNF(0.25, 0.25, Qi, detJ_unperturbed, F, nullptr, nullptr);
    EXPECT_NEAR(detJ_unperturbed, 1.0, 1e-12);

    // Provide a perturbed state_x scaling the triangle legs to (2, 3) -> detJ = 6.0
    // while leaving the stored node positions unchanged.
    ChVectorDynamic<> state_x(9);
    state_x.segment(0, 3) = ChVector3d(0, 0, 0).eigen();
    state_x.segment(3, 3) = ChVector3d(2, 0, 0).eigen();
    state_x.segment(6, 3) = ChVector3d(0, 3, 0).eigen();

    double detJ_perturbed = 0.0;
    face.ComputeNF(0.25, 0.25, Qi, detJ_perturbed, F, &state_x, nullptr);
    EXPECT_NEAR(detJ_perturbed, 6.0, 1e-12);
}

}  // namespace
