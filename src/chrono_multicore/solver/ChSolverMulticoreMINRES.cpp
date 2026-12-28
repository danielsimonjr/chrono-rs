// =============================================================================
// PROJECT CHRONO - http://projectchrono.org
//
// Copyright (c) 2016 projectchrono.org
// All rights reserved.
//
// Use of this source code is governed by a BSD-style license that can be found
// in the LICENSE file at the top level of the distribution and at
// http://projectchrono.org/license-chrono.txt.
//
// =============================================================================
// Authors: Hammad Mazhar
// =============================================================================

#include <cmath>
#include <limits>

#include "chrono_multicore/solver/ChSolverMulticore.h"

using namespace chrono;

uint ChSolverMulticoreMinRes::Solve(ChSchurProduct& SchurProduct, ChProjectConstraints& Project, const uint max_iter, const uint size, const VectorType& mb, VectorType& x) {
    current_iteration = 0;
    if (size == 0)
        return 0;

    real& residual = data_manager->measures.solver.residual;
    residual = 0;

    // Preserve the usual Eigen reduction order for well-scaled problems.
    auto norm = [](const VectorType& a) {
        const real squared = a.squaredNorm();
        return std::isnormal(squared) ? std::sqrt(squared) : a.stableNorm();
    };
    const real tolerance = data_manager->settings.solver.tol_speed;
    uint N = (uint)mb.size();

    v.resize(N);
    v_hat.resize(x.size());
    w.resize(N);
    w.setZero();
    Av.resize(x.size());

    real beta, c = 1, eta, norm_rMR, norm_r0, c_old = 1, s_old = 0, s = 0, alpha, beta_old, c_oold, s_oold, r1_hat, r1, r2, r3;
    SchurProduct(x, v_hat);
    v_hat = mb - v_hat;
    beta = norm(v_hat);
    w_old = w;
    eta = beta;
    norm_rMR = beta;
    norm_r0 = beta;
    v.setZero();
    w.setZero();

    if (beta == 0)
        return 0;
    residual = 1;
    if (residual < tolerance)
        return 0;

    auto direct_residual = [&](const VectorType& candidate) {
        SchurProduct(candidate, Av);
        Av = mb - Av;
        return norm(Av) / norm_r0;
    };
    // The iteration limit denotes nonconvergence. Record the actual residual of
    // the last accepted iterate, even if no Lanczos update was possible.
    auto breakdown = [&]() {
        const real actual = direct_residual(x);
        residual = std::isfinite(actual) ? actual : std::numeric_limits<real>::max();
        AtIterationEnd(residual, 0);
        current_iteration = max_iter;
        return max_iter;
    };
    if (!std::isfinite(beta))
        return breakdown();

    for (current_iteration = 0; current_iteration < (signed)max_iter; current_iteration++) {
        // Lanczos
        v_old = v;
        if (beta < std::numeric_limits<real>::min())
            v = v_hat / beta;
        else
            v = (real(1) / beta) * v_hat;
        SchurProduct(v, Av);
        alpha = v.dot(Av);
        v_hat = Av - alpha * v;
        v_hat -= beta * v_old;

        beta_old = beta;
        beta = norm(v_hat);

        // QR factorization
        c_oold = c_old;
        c_old = c;
        s_oold = s_old;
        s_old = s;
        r1_hat = c_old * alpha - c_oold * s_old * beta_old;
        // Scale extreme inputs before squaring, retaining the usual rounding
        // of the recurrence for ordinary pivots.
        const real scale = std::max(std::abs(r1_hat), beta);
        const bool safe = scale >= std::sqrt(CH_REAL_MIN) && scale < std::sqrt(CH_REAL_MAX / 2);
        const real pivot = safe ? std::sqrt(r1_hat * r1_hat + beta * beta) : std::hypot(r1_hat, beta);
        if (!(pivot > 0) || !std::isfinite(pivot))
            return breakdown();
        r1 = 1 / pivot;
        if (!std::isfinite(r1))
            return breakdown();
        r2 = s_old * alpha + c_oold * c_old * beta_old;
        r3 = s_oold * beta_old;

        // Givens Rotation
        c = r1_hat * r1;
        s = beta * r1;

        // Update
        w_oold = w_old;
        w_old = w;

        w = v - r3 * w_oold;
        w -= r2 * w_old;
        w *= r1;

        xMR = x + c * eta * w;
        if (!xMR.allFinite())
            return breakdown();
        norm_rMR = norm_rMR * std::abs(s);
        eta = -s * eta;
        residual = norm_rMR / norm_r0;

        // Confirm predicted convergence against b - A*x before publishing
        // the candidate. Keep the recurrence history for verified solves.
        if (residual < tolerance || residual == 0 || beta == 0) {
            const real actual = direct_residual(xMR);
            if (!std::isfinite(actual))
                return breakdown();
            if (actual == 0 || actual < tolerance) {
                if (residual == 0 || actual == 0)
                    residual = actual;
                x = xMR;
                AtIterationEnd(residual, 0);
                break;
            }
            residual = actual;
            if (beta == 0) {
                x = xMR;
                return breakdown();
            }
        }
        x = xMR;
        AtIterationEnd(residual, 0);
    }

    return current_iteration;
}
