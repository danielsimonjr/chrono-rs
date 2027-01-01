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
// Unit tests for Chrono::Multicore SPH fluid kernels (ChFluidKernels.h):
//   - poly6 must vanish outside its compact support dist > h
//   - grad_spiky must equal d(spiky)/dx = (-45 / (pi * h^6)) * (h - d)^2 * (xij / d)
//     for 0 < d <= h, and zero at d == 0 or d > h
//
// =============================================================================

#include <cmath>
#include "gtest/gtest.h"

#include "chrono_multicore/physics/ChFluidKernels.h"

using namespace chrono;

TEST(MulticoreFluidKernels, Poly6CompactSupport) {
    const real h = real(0.7);
    for (real q : {real(0.0), real(0.25), real(0.5), real(0.9), real(1.0)}) {
        const real d = q * h;
        const real expected = real(315.0) / (real(64.0) * real(F_PI) * std::pow(h, real(9))) * std::pow(h * h - d * d, real(3));
        EXPECT_NEAR(poly6(d, h), expected, real(1e-12) * std::max(real(1.0), std::abs(expected)));
    }
    for (real q : {real(1.01), real(1.5), real(2.0)}) {
        EXPECT_EQ(poly6(q * h, h), real(0.0)) << "poly6 must vanish for dist > h (q=" << q << ")";
    }
}

TEST(MulticoreFluidKernels, GradSpikyMatchesDerivativeAndBounds) {
    const real h = real(0.7);
    const real3 u = Normalize(real3(real(2.0), real(3.0), real(6.0)));
    const real eps = real(1e-6);

    for (real q : {real(0.2), real(0.5), real(0.85)}) {
        const real d = q * h;
        const real3 xij = u * d;
        const real3 g = grad_spiky(xij, d, h);
        const real fd = (spiky(d + eps, h) - spiky(d - eps, h)) / (real(2.0) * eps);
        const real3 expected = u * fd;
        const real tol = real(1e-5) * std::max(real(1.0), Length(expected));
        EXPECT_NEAR(g.x, expected.x, tol);
        EXPECT_NEAR(g.y, expected.y, tol);
        EXPECT_NEAR(g.z, expected.z, tol);
    }

    const real3 at_zero = grad_spiky(real3(real(0.0)), real(0.0), h);
    EXPECT_TRUE(std::isfinite(at_zero.x) && std::isfinite(at_zero.y) && std::isfinite(at_zero.z));
    EXPECT_EQ(at_zero.x, real(0.0));
    EXPECT_EQ(at_zero.y, real(0.0));
    EXPECT_EQ(at_zero.z, real(0.0));

    const real d_out = real(1.5) * h;
    const real3 outside = grad_spiky(u * d_out, d_out, h);
    EXPECT_EQ(outside.x, real(0.0));
    EXPECT_EQ(outside.y, real(0.0));
    EXPECT_EQ(outside.z, real(0.0));
}
