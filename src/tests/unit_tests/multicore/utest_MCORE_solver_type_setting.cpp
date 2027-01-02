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
// Unit tests verifying that setting settings.solver.solver_type directly on a
// ChSystemMulticoreNSC selects the requested solver on the next step (#1025).
//
// =============================================================================

#include <gtest/gtest.h>

#include "chrono_multicore/physics/ChSystemMulticore.h"
#include "chrono_multicore/solver/ChIterativeSolverMulticore.h"

using namespace chrono;

TEST(MulticoreSolverTypeSetting, ChangeSolverTypeSelectsKrylovSolvers) {
    ChSystemMulticoreNSC sys;
    auto iter_solver = std::static_pointer_cast<ChIterativeSolverMulticoreNSC>(sys.GetSolver());

    sys.ChangeSolverType(SolverType::CONJUGATE_GRADIENT);
    EXPECT_NE(dynamic_cast<ChSolverMulticoreCG*>(iter_solver->solver), nullptr);

    sys.ChangeSolverType(SolverType::MINIMUM_RESIDUAL);
    EXPECT_NE(dynamic_cast<ChSolverMulticoreMinRes*>(iter_solver->solver), nullptr);
}

TEST(MulticoreSolverTypeSetting, DirectSettingSyncsActiveSolver) {
    ChSystemMulticoreNSC sys;
    auto iter_solver = std::static_pointer_cast<ChIterativeSolverMulticoreNSC>(sys.GetSolver());
    ASSERT_NE(dynamic_cast<ChSolverMulticoreAPGD*>(iter_solver->solver), nullptr);

    // Modify settings.solver.solver_type directly without calling ChangeSolverType().
    sys.GetSettings()->solver.solver_type = SolverType::BB;
    sys.DoStepDynamics(0.01);
    EXPECT_NE(dynamic_cast<ChSolverMulticoreBB*>(iter_solver->solver), nullptr);

    sys.GetSettings()->solver.solver_type = SolverType::GAUSS_SEIDEL;
    sys.DoStepDynamics(0.01);
    EXPECT_NE(dynamic_cast<ChSolverMulticoreGS*>(iter_solver->solver), nullptr);

    sys.GetSettings()->solver.solver_type = SolverType::SPGQP;
    sys.DoStepDynamics(0.01);
    EXPECT_NE(dynamic_cast<ChSolverMulticoreSPGQP*>(iter_solver->solver), nullptr);

    // Unsupported setting values must leave the active solver intact (no crash).
    ChSolverMulticore* spgqp_ptr = iter_solver->solver;
    sys.GetSettings()->solver.solver_type = SolverType::STEEPEST_DESCENT;
    sys.DoStepDynamics(0.01);
    EXPECT_EQ(iter_solver->solver, spgqp_ptr);
}
