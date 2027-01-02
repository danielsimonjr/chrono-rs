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
// Unit tests for ChSolverMulticoreCG on vector sizes that are not multiples of
// 3 (regression test for out-of-bounds reads in Convergence_Norm).
//
// =============================================================================

#include <gtest/gtest.h>

#include "chrono_multicore/solver/ChSolverMulticore.h"

using namespace chrono;

TEST(MulticoreCGSolver, NonMultipleOfThreeSizes) {
    ChMulticoreDataManager manager;
    ChSolverMulticoreCG solver;
    solver.Setup(&manager);
    ChProjectNone project;

    for (int n : {1, 2, 4, 5, 7}) {
        SCOPED_TRACE(n);
        ChSchurProductBilateral product;
        product.NschurB.resize(n, n);
        VectorType b(n);
        for (int i = 0; i < n; i++) {
            product.NschurB.coeffRef(i, i) = real(i + 2);
            b[i] = real((i + 1) * (i + 2));
        }

        VectorType x = VectorType::Zero(n);
        solver.Solve(product, project, 50, static_cast<uint>(n), b, x);
        ASSERT_TRUE(x.allFinite());
        for (int i = 0; i < n; i++) {
            EXPECT_NEAR(x[i], real(i + 1), real(1e-3));
        }
    }
}
