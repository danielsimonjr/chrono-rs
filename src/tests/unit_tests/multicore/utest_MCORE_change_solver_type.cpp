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
// Unit tests for ChIterativeSolverMulticoreNSC::ChangeSolverType (#1014):
//   - CONJUGATE_GRADIENT installs ChSolverMulticoreCG
//   - MINIMUM_RESIDUAL installs ChSolverMulticoreMinRes
//   - unsupported SolverType values leave the existing valid solver untouched
//     instead of deleting it and leaving a dangling pointer
//
// =============================================================================

#include <gtest/gtest.h>

#include "chrono_multicore/physics/ChSystemMulticore.h"
#include "chrono_multicore/solver/ChIterativeSolverMulticore.h"

using namespace chrono;

TEST(MulticoreChangeSolverType, SupportsCGAndMinResAndRejectsUnsupported) {
    ChSystemMulticoreNSC sys;
    auto iter_solver = std::static_pointer_cast<ChIterativeSolverMulticoreNSC>(sys.GetSolver());
    ASSERT_NE(iter_solver->solver, nullptr);
    EXPECT_NE(dynamic_cast<ChSolverMulticoreAPGD*>(iter_solver->solver), nullptr);

    sys.ChangeSolverType(SolverType::CONJUGATE_GRADIENT);
    ASSERT_NE(iter_solver->solver, nullptr);
    EXPECT_NE(dynamic_cast<ChSolverMulticoreCG*>(iter_solver->solver), nullptr);
    EXPECT_EQ(sys.GetSettings()->solver.solver_type, SolverType::CONJUGATE_GRADIENT);

    sys.ChangeSolverType(SolverType::MINIMUM_RESIDUAL);
    ASSERT_NE(iter_solver->solver, nullptr);
    ChSolverMulticore* minres_ptr = iter_solver->solver;
    EXPECT_NE(dynamic_cast<ChSolverMulticoreMinRes*>(minres_ptr), nullptr);
    EXPECT_EQ(sys.GetSettings()->solver.solver_type, SolverType::MINIMUM_RESIDUAL);

    // Unsupported SolverType values must keep the active solver intact (no dangling pointer / double-free).
    for (SolverType unsupported : {SolverType::STEEPEST_DESCENT, SolverType::GRADIENT_DESCENT,
                                   SolverType::CONJUGATE_GRADIENT_SQUARED, SolverType::BICONJUGATE_GRADIENT,
                                   SolverType::BICONJUGATE_GRADIENT_STAB, SolverType::QUASI_MINIMUM_RESIDUAL,
                                   SolverType::PDIP}) {
        sys.ChangeSolverType(unsupported);
        EXPECT_EQ(iter_solver->solver, minres_ptr);
        EXPECT_EQ(sys.GetSettings()->solver.solver_type, SolverType::MINIMUM_RESIDUAL);
    }

    // Subsequent step and system destruction must remain memory-safe.
    sys.DoStepDynamics(0.01);
}
