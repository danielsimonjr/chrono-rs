// Copyright (c) 2026 projectchrono.org. BSD license, see LICENSE.

#include <cmath>
#include <limits>
#include <gtest/gtest.h>

#include "chrono_multicore/solver/ChIterativeSolverMulticore.h"

using namespace chrono;

namespace {
constexpr real tolerance = sizeof(real) == 8 ? 1e-12 : 1e-5;

// Expose the stored bilateral block without building an entire dynamics scene.
class Stabilizer : public ChIterativeSolverMulticore {
  public:
    explicit Stabilizer(ChMulticoreDataManager* manager) : ChIterativeSolverMulticore(manager) {
        bilateral_solver->Setup(manager);
        manager->system_timer.AddTimer("ChIterativeSolverMulticore_Stab");
        SchurProductBilateral.NschurB = Matrix<real, 2, 2>::Ones().sparseView();
    }
    ~Stabilizer() override {
        delete data_manager->rigid_rigid;
        delete data_manager->bilateral;
    }
    void RunTimeStep() override {}
    void ComputeImpulses() override {}
};
}  // namespace

TEST(MulticoreMINRES, ScalarScalesAndExactTermination) {
    ChMulticoreDataManager manager;
    ChSolverMulticoreMinRes solver;
    solver.Setup(&manager);
    ChProjectNone project;
    ChSchurProductBilateral product;
    product.NschurB.resize(1, 1);
    const real large = sizeof(real) == 8 ? 1e200 : 1e25;
    const VectorType b = VectorType::Ones(1);
    for (real a : {real(1), large, real(1) / large, real(0)}) {
        SCOPED_TRACE(a);
        product.NschurB.coeffRef(0, 0) = a;
        manager.settings.solver.tol_speed = tolerance;
        VectorType x = VectorType::Zero(1);
        auto iterations = solver.Solve(product, project, 5, 1, b, x);
        ASSERT_TRUE(x.allFinite());
        real actual = std::abs(1 - a * x[0]);
        EXPECT_LE(std::abs(manager.measures.solver.residual - actual), tolerance);
        EXPECT_EQ(manager.measures.solver.maxd_hist.back(), manager.measures.solver.residual);
        if (a == 0) {
            EXPECT_EQ(iterations, 5u);
            EXPECT_EQ(x[0], 0);
            EXPECT_EQ(actual, 1);
        } else {
            EXPECT_EQ(iterations, 0u);
            EXPECT_LE(actual, tolerance);
        }
    }
    manager.settings.solver.tol_speed = 0;
    product.NschurB.coeffRef(0, 0) = 2;
    VectorType x = VectorType::Zero(1);
    EXPECT_EQ(solver.Solve(product, project, 5, 1, b, x), 0u);
    EXPECT_EQ(x[0], real(0.5));
    EXPECT_EQ(manager.measures.solver.residual, 0);

    // The rotated residual vanishes, but 107 * (1/107) rounds below 1.
    product.NschurB.coeffRef(0, 0) = 107;
    x.setZero();
    EXPECT_EQ(solver.Solve(product, project, 5, 1, b, x), 5u);
    EXPECT_GT(manager.measures.solver.residual, 0);
    EXPECT_EQ(manager.measures.solver.residual, std::abs(1 - 107 * x[0]));
}

TEST(MulticoreMINRES, StabilizationKeepsFiniteWarmStartOnInconsistentRows) {
    for (real initial : {real(0), real(2)}) {
        ChMulticoreDataManager manager;
        Stabilizer solver(&manager);
        manager.num_unilaterals = 1;
        manager.num_bilaterals = 2;
        manager.settings.solver.max_iteration_bilateral = 5;
        manager.settings.solver.tol_speed = tolerance;
        auto& data = manager.host_data;
        data.R_full.resize(3);
        data.R_full << 0, 1, -1;
        data.gamma.resize(3);
        data.gamma << 7, initial, -initial;
        solver.PerformStabilization();
        EXPECT_EQ(manager.measures.solver.total_iteration, 5);
        EXPECT_EQ(solver.GetResidual(), 1);
        ASSERT_TRUE(data.gamma.allFinite());
        EXPECT_EQ(data.gamma[0], 7);
        EXPECT_EQ(data.gamma[1], initial);
        EXPECT_EQ(data.gamma[2], -initial);

        data.R_full[2] = 1;
        solver.PerformStabilization();
        EXPECT_LT(solver.GetResidual(), tolerance);
        EXPECT_NEAR(data.gamma[1] + data.gamma[2], 1, tolerance);
    }
}
