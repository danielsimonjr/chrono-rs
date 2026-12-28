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
// Author: Radu Serban
// =============================================================================
//
// Unit test for CompositeInertia utility.
//
// =============================================================================

#include "gtest/gtest.h"

#include "chrono/physics/ChMassProperties.h"
#include "chrono/core/ChRotation.h"

using namespace chrono;

double tol = 1e-4;

// ====================================================================================

static void TestVector(const ChVector3d& v1, const ChVector3d& v2, double tolerance) {
    ASSERT_NEAR(v1.x(), v2.x(), tolerance);
    ASSERT_NEAR(v1.y(), v2.y(), tolerance);
    ASSERT_NEAR(v1.z(), v2.z(), tolerance);
}

// ====================================================================================

TEST(CompositeInertia, hemispheres) {
    // Add top and bottom hemispheres (z direction, with center at specified height)
    double height = 2;

    double r = 1.5;
    double rho = 50;
    double mass = CH_2_3 * CH_PI * rho * std::pow(r, 3);
    double offset = (3.0 / 8.0) * r;
    double Jxx = (83.0 / 320.0) * mass * r * r;
    double Jyy = Jxx;
    double Jzz = (2.0 / 5.0) * mass * r * r;

    CompositeInertia comp;

    comp.AddComponent(ChFrame<>(ChVector3d(0, 0, height + offset), ChQuaternion<>(1, 0, 0, 0)), mass, ChMatrix33<>(ChVector3d(Jxx, Jyy, Jzz)));

    comp.AddComponent(ChFrame<>(ChVector3d(0, 0, height - offset), QuatFromAngleX(CH_PI)), mass, ChMatrix33<>(ChVector3d(Jxx, Jyy, Jzz)));

    double c_mass = comp.GetMass();
    ChVector3d c_com = comp.GetCOM();
    ChMatrix33<> c_inertia = comp.GetInertia();

    // Inertia properties of equivalent sphere
    double s_mass = 2 * mass;
    ChVector3d s_com(0, 0, height);
    double s_J = (2.0 / 5.0) * s_mass * r * r;
    ChMatrix33<> s_inertia(ChVector3d(s_J, s_J, s_J));

    // Check
    ASSERT_NEAR(c_mass, s_mass, tol);
    TestVector(c_com, s_com, tol);
    ASSERT_NEAR((c_inertia - s_inertia).norm(), 0.0, tol);
}

// ====================================================================================

TEST(CompositeInertia, boxes) {
    ChVector3d center(1, 2, 3);
    double hx = 2;
    double hy = 4;
    double hz = 6;
    double rho = 100;

    // Create composite of multiple boxes in all 3 directions
    int nx = 5;
    int ny = 3;
    int nz = 2;

    double hx1 = hx / nx;
    double hy1 = hy / ny;
    double hz1 = hz / nz;

    double mass1 = 8 * hx1 * hy1 * hz1 * rho;
    ChMatrix33<> inertia1(ChVector3d(mass1 * (hy1 * hy1 + hz1 * hz1) / 3, mass1 * (hx1 * hx1 + hz1 * hz1) / 3, mass1 * (hx1 * hx1 + hy1 * hy1) / 3));

    CompositeInertia comp;

    for (int ix = 0; ix < nx; ix++) {
        double cx = ix * 2 * (hx - hx1) / (nx - 1.0) + center.x() - hx + hx1;
        for (int iy = 0; iy < ny; iy++) {
            double cy = iy * 2 * (hy - hy1) / (ny - 1.0) + center.y() - hy + hy1;
            for (int iz = 0; iz < nz; iz++) {
                double cz = iz * 2 * (hz - hz1) / (nz - 1.0) + center.z() - hz + hz1;
                comp.AddComponent(ChFrame<>(ChVector3d(cx, cy, cz), ChQuaternion<>(1, 0, 0, 0)), mass1, inertia1);
            }
        }
    }

    double c_mass = comp.GetMass();
    ChVector3d c_com = comp.GetCOM();
    ChMatrix33<> c_inertia = comp.GetInertia();

    // Inertia properties of single box
    double b_mass = 8 * hx * hy * hz * rho;
    ChVector3d b_com = center;
    ChMatrix33<> b_inertia(ChVector3d(b_mass * (hy * hy + hz * hz) / 3, b_mass * (hx * hx + hz * hz) / 3, b_mass * (hx * hx + hy * hy) / 3));

    // Check
    ASSERT_NEAR(c_mass, b_mass, tol);
    TestVector(c_com, b_com, tol);
    ASSERT_NEAR((c_inertia - b_inertia).norm(), 0.0, tol);
}

// ====================================================================================

TEST(CompositeInertia, hollow_sphere) {
    double r_out = 2.3;
    double r_in = 2.1;
    double rho = 50;

    // Hollow sphere as a composite
    CompositeInertia comp;

    double mass_out = CH_4_3 * CH_PI * rho * std::pow(r_out, 3);
    double mass_in = CH_4_3 * CH_PI * rho * std::pow(r_in, 3);

    double J_out = (2.0 / 5.0) * mass_out * r_out * r_out;
    double J_in = (2.0 / 5.0) * mass_in * r_in * r_in;

    comp.AddComponent(ChFrame<>(), mass_out, ChMatrix33<>(J_out));
    comp.AddComponent(ChFrame<>(), mass_in, ChMatrix33<>(J_in), true);

    double c_mass = comp.GetMass();
    ChVector3d c_com = comp.GetCOM();
    ChMatrix33<> c_inertia = comp.GetInertia();

    // Inertia properties of hollow sphere
    double s_mass = CH_4_3 * CH_PI * rho * (std::pow(r_out, 3) - std::pow(r_in, 3));
    double s_J = (2.0 / 5.0) * s_mass * (std::pow(r_out, 5) - std::pow(r_in, 5)) / (std::pow(r_out, 3) - std::pow(r_in, 3));
    ChMatrix33<> s_inertia(s_J);

    // Check
    ASSERT_NEAR(c_mass, s_mass, tol);
    ASSERT_NEAR(c_com.Length(), 0.0, tol);
    ASSERT_NEAR((c_inertia - s_inertia).norm(), 0.0, tol);
}

TEST(ChInertiaUtils, transverse_moment) {
    // The squared norm of this offset rounds to the axial square alone.
    const double x = 134217728.;  // 2^27
    const ChMatrix33d J(0.5);
    const ChMatrix33d R(1.);
    for (int i = 0; i < 3; ++i) {
        int j = (i + 1) % 3;
        ChVector3d d = VNULL;
        d[j] = 1.;
        EXPECT_EQ(ChInertiaUtils::TranslateInertia(J, d, 1.)(i, i), 1.5);
        d[i] = x;
        ChMatrix33d t;
        ChInertiaUtils::TranslateInertia(J, d, 1., t);
        EXPECT_EQ(ChInertiaUtils::TranslateInertia(J, d, 1.)(i, i), 1.5);
        EXPECT_EQ(t(i, i), 1.5);
        EXPECT_EQ(t(i, j), -x);
        EXPECT_EQ(t(j, i), -x);
        EXPECT_GT(t(i, i) * t(j, j) - t(i, j) * t(j, i), 0.);

        ChMatrix33d cluster;
        double mass;
        ChVector3d center;
        ChInertiaUtils::InertiaFromCluster({d, -d}, {R, R}, {J, J}, {1., 1.}, cluster, mass, center);
        EXPECT_EQ(mass, 2.);
        TestVector(center, VNULL, 0.);
        EXPECT_EQ(cluster(i, i), 3.);
        EXPECT_EQ(cluster(i, j), -2. * x);
        EXPECT_EQ(cluster(j, i), -2. * x);
    }
}

TEST(CompositeInertia, distant_reference) {
    for (double x : {0., 134217728., 6371000.}) {
        const double moment = x == 6371000. ? 0.001 : 0.5;
        const ChMatrix33d J(moment);
        CompositeInertia comp;
        comp.AddComponent(ChFramed(ChVector3d(x, 0, 0), QUNIT), 1., J);
        EXPECT_EQ(comp.GetMass(), 1.);
        TestVector(comp.GetCOM(), ChVector3d(x, 0, 0), 0.);
        EXPECT_NEAR((comp.GetInertia() - J).norm(), 0., 1e-14);
        EXPECT_EQ(comp.GetInertiaReference()(1, 1), moment + x * x);

        comp.AddComponent(ChFramed(ChVector3d(x + 2., 0, 0), QUNIT), 1., J);
        TestVector(comp.GetCOM(), ChVector3d(x + 1., 0, 0), 0.);
        const ChMatrix33d pair(ChVector3d(2 * moment, 2 * moment + 2., 2 * moment + 2.));
        EXPECT_NEAR((comp.GetInertia() - pair).norm(), 0., 1e-14);
    }
}

TEST(CompositeInertia, rotated_offset_void) {
    for (double x : {0., 134217728.}) {
        CompositeInertia comp;
        comp.AddComponent(ChFramed(ChVector3d(x, 0, 0), QUNIT), 3., ChMatrix33d(10.));
        // The quarter turn exchanges X and Y. Removing the offset mass also
        // subtracts 3/2 from the two moments transverse to the displacement.
        comp.AddComponent(ChFramed(ChVector3d(x + 1., 0, 0), QuatFromAngleZ(CH_PI_2)), 1.,
                          ChMatrix33d(ChVector3d(1., 2., 2.)), true);
        EXPECT_EQ(comp.GetMass(), 2.);
        TestVector(comp.GetCOM(), ChVector3d(x - 0.5, 0, 0), 0.);
        const ChMatrix33d expected(ChVector3d(8., 7.5, 6.5));
        EXPECT_NEAR((comp.GetInertia() - expected).norm(), 0., 1e-14);
    }
}
