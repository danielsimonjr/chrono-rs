// =============================================================================
// PROJECT CHRONO - http://projectchrono.org
//
// Copyright (c) 2014 projectchrono.org
// All rights reserved.
//
// Use of this source code is governed by a BSD-style license that can be found
// in the LICENSE file at the top level of the distribution and at
// http://projectchrono.org/license-chrono.txt.
//
// =============================================================================
// Authors: Alessandro Tasora, Radu Serban
// =============================================================================

#include "chrono/solver/ChSolverAPGD.h"

#include "chrono/solver/ChConstraintContactNormal.h"
#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <sstream>
#include <string>
#include <valarray>
#include <vector>

namespace chrono {

// Register into the object factory, to enable run-time dynamic creation and persistence
CH_FACTORY_REGISTER(ChSolverAPGD)

ChSolverAPGD::ChSolverAPGD() : nc(0), residual(0.0) {}

double ChSolverAPGD::Solve(ChSystemDescriptor& sysd) {
    if (!sysd.SupportsSchurComplement()) {
        std::cerr << "\n\nChSolverAPGD: Can NOT use APGD solver if\n"
                  << " - there are stiffness or damping matrices, or\n "
                  << " - no inverse mass matrix was provided" << std::endl;
        throw std::runtime_error("ChSolverAPGD: System descriptor does not support Schur complement-based solvers.");
    }

    // Update auxiliary data in all constraints
    sysd.SchurComplementUpdateConstraints(false);

    m_iterations = 0;
    nc = sysd.CountActiveConstraints();
    gamma_hat.resize(nc);
    gammaNew.resize(nc);
    g.resize(nc);
    y.resize(nc);
    gamma.resize(nc);
    yNew.resize(nc);
    r.resize(nc);
    tmp.resize(nc);

    residual = 10e30;

    // Compute the RHS vector in the Schur complement equation N*l = b_schur
    // Cache M^-1 * f in 'Mif'
    ChVectorDynamic<> Mif;
    sysd.SchurComplementRHS(r, &Mif);

    // If no constraints, return now. Variables contain M^-1 * f after call to SchurComplementRHS.
    // This early exit is needed, else we get division by zero and a potential infinite loop.
    if (nc == 0) {
        return 0;
    }

    // (1) gamma_0 = zeros(nc,1)
    if (m_warm_start) {
        sysd.SchurComplementIncrementVariables();
    } else {
        for (auto& constraint : sysd.GetConstraints())
            constraint->SetLagrangeMultiplier(0);
    }
    sysd.FromConstraintsToVector(gamma);

    std::fill(violation_history.begin(), violation_history.end(), 0.0);
    std::fill(dlambda_history.begin(), dlambda_history.end(), 0.0);

    // Start rollback at a feasible seed, including when the iteration budget is zero.
    if (!gamma.allFinite() || !r.allFinite())
        throw std::runtime_error("APGD requires finite multipliers and right-hand side");
    sysd.ConstraintsProject(gamma);
    gamma_hat = gamma;
    y = gamma;

    // The displacement to the all-ones vector may vanish or lie in the null
    // space of N. The largest available positive diagonal then supplies a
    // starting scale. Unit scale also handles a completely zero operator.
    tmp = gamma.array() - 1.0;
    const double distance = tmp.stableNorm();
    sysd.SchurComplementProduct(yNew, tmp);
    const double image = yNew.stableNorm();
    double L = 0;
    const auto valid_scale = [](double x) { return x > 0 && std::isfinite(x); };
    if (distance > 0 && image > 0)
        L = image / distance;
    if (!valid_scale(L)) {
        L = 0;
        // A system-level inverse bypasses the per-row diagonal cache.
        // Probe the operator on the RHS direction instead, then the axes
        // if that too is a null vector.
        if (sysd.HasMassInverse()) {
            tmp = r;
            const double norm = tmp.stableNorm();
            if (norm > 0) {
                tmp /= norm;
                sysd.SchurComplementProduct(yNew, tmp);
                L = yNew.stableNorm();
            }
            for (int i = 0; !valid_scale(L) && i < nc; ++i) {
                tmp.setZero();
                tmp(i) = 1;
                sysd.SchurComplementProduct(yNew, tmp);
                L = yNew.stableNorm();
            }
        } else {
            for (const auto& row : sysd.GetConstraints()) {
                if (row->IsActive() && std::isfinite(row->GetSchurComplement()))
                    L = std::max(L, row->GetSchurComplement());
            }
        }
        if (!valid_scale(L))
            L = 1;
    }

    // The cohesive projection releases an over-tensile contact to zero.
    // Use the initial search scale for this discontinuous projection, fixed
    // across iterations so that rollback errors remain comparable.
    double probe = 1.0 / (static_cast<double>(nc) * nc);
    double tiny_scale = 0;
    for (const auto& row : sysd.GetConstraints()) {
        const auto* normal = dynamic_cast<const ChConstraintContactNormal*>(row);
        if (normal && normal->IsActive() && normal->GetCohesion() > 0) {
            // The quotient can be finite even when the reciprocal overflows.
            if (L < std::numeric_limits<double>::min())
                tiny_scale = L;
            else
                probe = 1.0 / L;
            break;
        }
    }
    ChVectorDynamic<> gradient(nc);
    auto projected_norm = [&](const ChVectorDynamic<>& point) {
        sysd.SchurComplementProduct(gradient, point);
        gradient -= r;
        // A finite seed minus a finite offset can overflow. Shorten only
        // that unrepresentable probe, retaining a common step for the cone.
        double step = probe;
        double divisor = tiny_scale;
        const auto trial = [&](int i) {
            return point(i) - (divisor > 0 ? gradient(i) / divisor : step * gradient(i));
        };
        for (int retry = 0;; ++retry) {
            for (int i = 0; i < nc; ++i)
                tmp(i) = trial(i);
            if (tmp.allFinite())
                break;
            if (retry == 64 || !gradient.allFinite())
                throw std::runtime_error("Nonfinite APGD gradient projection");
            divisor = 0;
            step = std::min(step, 1.0) * 0.5;
        }
        sysd.ConstraintsProject(tmp);
        for (int i = 0; i < nc; ++i) {
            // Do not subtract two large, nearly equal multipliers when
            // projection left the step unchanged.
            if (tmp(i) != trial(i)) {
                const double change = point(i) - tmp(i);
                gradient(i) = divisor > 0 ? change * divisor : change / step;
            }
        }
        const double error = gradient.stableNorm();
        if (!std::isfinite(error))
            throw std::runtime_error("Nonfinite APGD residual");
        return error;
    };
    residual = projected_norm(gamma);

    double theta = 1;
    for (; m_iterations < m_max_iterations && residual >= m_tolerance; ++m_iterations) {
        // f(y) = 0.5 y' N y - y' r. All trials, including retries, use the
        // same gradient and projection. The exact quadratic upper-bound test
        // reduces to d' N d <= L d' d without subtracting close objectives.
        sysd.SchurComplementProduct(g, y);
        g -= r;
        bool accepted = false;
        for (int retry = 0; retry < 64 && std::isfinite(L); ++retry, L *= 2) {
            gammaNew = y - g / L;
            if (!gammaNew.allFinite())
                continue;
            sysd.ConstraintsProject(gammaNew);
            yNew = gammaNew - y;
            if (yNew.isZero(0)) {
                accepted = true;
                break;
            }
            sysd.SchurComplementProduct(tmp, yNew);
            const double curvature = yNew.dot(tmp);
            const double bound = yNew.dot(L * yNew);
            if (std::isfinite(curvature) && std::isfinite(bound) && curvature <= bound) {
                accepted = true;
                break;
            }
        }
        // Never commit a rejected trial. A failed search returns the best
        // feasible point and its projected residual, even for singular N.
        if (!accepted)
            break;

        const double error = projected_norm(gammaNew);
        if (error < residual) {
            residual = error;
            gamma_hat = gammaNew;
        }
        if (residual < m_tolerance)
            break;

        const double theta2 = theta * theta;
        double next = (-theta2 + theta * std::sqrt(theta2 + 4.0)) / 2;
        const double beta = theta * (1.0 - theta) / (theta2 + next);
        yNew = gammaNew + beta * (gammaNew - gamma);
        if (g.dot(gammaNew - gamma) > 0) {
            yNew = gammaNew;
            next = 1;
        }
        L = std::max(0.9 * L, std::numeric_limits<double>::denorm_min());
        if (record_violation_history)
            AtIterationEnd(residual, (gammaNew - gamma).lpNorm<Eigen::Infinity>(), m_iterations);
        theta = next;
        gamma = gammaNew;
        y = yNew;
    }

    if (verbose)
        std::cout << "Residual: " << residual << ", Iter: " << m_iterations << std::endl;

    // (33) return Value at time step t_(l+1), gamma_(l+1) := gamma_hat
    sysd.FromVectorToConstraints(gamma_hat);

    // Resulting PRIMAL variables:
    // compute the primal variables as   v = (M^-1)(f + Cq'*l)
    sysd.SchurComplementIncrementVariables(&Mif);

    return residual;
}

}  // end namespace chrono
