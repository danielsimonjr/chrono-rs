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
//
// Unit tests for ChSolverMulticore::LargestEigenValue initialization across
// multiple solver instances and changing vector sizes (#1016).
//
// =============================================================================

#include <gtest/gtest.h>

#include "chrono_multicore/solver/ChSolverMulticore.h"

using namespace chrono;

TEST(MulticoreLargestEigenValue, SeparateInstancesAndResizedVectors) {
    ChMulticoreDataManager manager;
    manager.settings.solver.max_power_iteration = 50;
    manager.settings.solver.power_iter_tolerance = real(1e-8);

    // First solver instance: establishes the largest eigenvalue for a 2x2 matrix.
    ChSolverMulticoreAPGD solver1;
    solver1.Setup(&manager);
    ChSchurProductBilateral prod1;
    prod1.NschurB.resize(2, 2);
    prod1.NschurB.coeffRef(0, 0) = real(5.0);
    prod1.NschurB.coeffRef(1, 1) = real(2.0);
    VectorType temp1 = VectorType::Zero(2);
    real eig1 = solver1.LargestEigenValue(prod1, temp1);
    EXPECT_NEAR(eig1, real(5.0), real(1e-4));

    // Second independent solver instance: must initialize its own eigen_vec even
    // though solver1 already ran LargestEigenValue.
    ChSolverMulticoreAPGD solver2;
    solver2.Setup(&manager);
    ChSchurProductBilateral prod2;
    prod2.NschurB.resize(3, 3);
    prod2.NschurB.coeffRef(0, 0) = real(2.0);
    prod2.NschurB.coeffRef(1, 1) = real(7.0);
    prod2.NschurB.coeffRef(2, 2) = real(3.0);
    VectorType temp2 = VectorType::Zero(3);
    real eig2 = solver2.LargestEigenValue(prod2, temp2);
    EXPECT_NEAR(eig2, real(7.0), real(1e-4));

    // Growing temp.size() on solver1 must re-initialize eigen_vec so the newly
    // added entries participate in power iteration.
    ChSchurProductBilateral prod3;
    prod3.NschurB.resize(5, 5);
    prod3.NschurB.coeffRef(0, 0) = real(1.0);
    prod3.NschurB.coeffRef(1, 1) = real(1.0);
    prod3.NschurB.coeffRef(2, 2) = real(1.0);
    prod3.NschurB.coeffRef(3, 3) = real(1.0);
    prod3.NschurB.coeffRef(4, 4) = real(9.0);
    VectorType temp3 = VectorType::Zero(5);
    real eig3 = solver1.LargestEigenValue(prod3, temp3);
    EXPECT_NEAR(eig3, real(9.0), real(1e-4));
}
