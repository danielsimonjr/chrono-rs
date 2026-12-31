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
// Unit test for CRMTerrain::Synchronize moving-patch grid index alignment (#999):
//   Each shift relocates (m_Ishift + 1) X columns and shifts BCE walls and the
//   computational domain by spacing * (m_Ishift + 1). m_Irear and m_Ifront must
//   advance by (m_Ishift + 1) as well so repeated moves keep SPH particles
//   aligned with the shifted domain with no coincident particles or trailing drift.
//
// =============================================================================

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>
#include <gtest/gtest.h>

#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono_vehicle/terrain/CRMTerrain.h"

using namespace chrono;
using namespace chrono::fsi;
using namespace chrono::fsi::sph;
using namespace chrono::vehicle;

TEST(CRMTerrainMovingPatch, RepeatedShiftsStayAlignedWithoutOverlap) {
    ChSystemSMC sys;
    const double spacing = 0.1;
    const double patch_len = 1.0;
    const double patch_wid = 0.2;
    const double patch_dep = 0.2;
    const double buffer_dist = 0.3;
    const double shift_dist = 0.3;  // m_Ishift = 3 -> 4 columns (0.4 m) per move

    auto sentinel = chrono_types::make_shared<ChBody>();
    sentinel->SetFixed(true);
    sentinel->SetPos(ChVector3d(0.0, 0.0, 0.2));
    sys.AddBody(sentinel);

    CRMTerrain terrain(sys, spacing);
    terrain.SetGravitationalAcceleration(ChVector3d(0, 0, -9.81));
    terrain.SetStepSizeCFD(1e-4);

    ChFsiFluidSystemSPH::SoilProperties mat_props;
    mat_props.density = 1700.0;
    mat_props.Young_modulus = 1e6;
    mat_props.Poisson_ratio = 0.3;
    mat_props.mu_I0 = 0.04;
    mat_props.mu_fric_s = 0.7;
    mat_props.mu_fric_2 = 0.7;
    mat_props.average_diam = 0.005;
    mat_props.cohesion_coeff = 0.0;
    terrain.SetCrmSPH(mat_props);

    ChFsiFluidSystemSPH::SPHParameters sph_params;
    sph_params.integration_scheme = IntegrationScheme::RK2;
    sph_params.initial_spacing = spacing;
    sph_params.d0_multiplier = 1.0;
    sph_params.free_surface_threshold = 2.4;
    sph_params.artificial_viscosity = 0.5;
    sph_params.viscosity_method = ViscosityMethod::ARTIFICIAL_BILATERAL;
    sph_params.boundary_method = BoundaryMethod::ADAMI;
    terrain.SetSPHParameters(sph_params);

    terrain.ConstructMovingPatch({patch_len, patch_wid, patch_dep}, sentinel, buffer_dist, shift_dist);
    terrain.Initialize();

    auto domain0 = terrain.GetFluidSystemSPH()->GetComputationalDomain();

    // Trigger 2 consecutive patch shifts (each shifts 4 grid columns = 0.4 m -> 0.8 m total).
    sentinel->SetPos(ChVector3d(0.8, 0.0, 0.2));
    terrain.Synchronize(0.0);
    ASSERT_TRUE(terrain.PatchMoved());

    sentinel->SetPos(ChVector3d(1.2, 0.0, 0.2));
    terrain.Synchronize(0.1);
    ASSERT_TRUE(terrain.PatchMoved());

    auto domain2 = terrain.GetFluidSystemSPH()->GetComputationalDomain();
    const double expected_shift = 2.0 * spacing * (std::round(shift_dist / spacing) + 1.0);
    EXPECT_NEAR(domain2.min.x() - domain0.min.x(), expected_shift, 1e-5);
    EXPECT_NEAR(domain2.max.x() - domain0.max.x(), expected_shift, 1e-5);

    auto positions = terrain.GetFluidSystemSPH()->GetPositions(MarkerGroup::FLUID);
    ASSERT_FALSE(positions.empty());

    double min_x = std::numeric_limits<double>::max();
    double max_x = std::numeric_limits<double>::lowest();
    for (const auto& p : positions) {
        min_x = std::min(min_x, static_cast<double>(p.x));
        max_x = std::max(max_x, static_cast<double>(p.x));
    }

    // All SPH particles must span [0.8, 1.8] with no particles left behind at x = 0.7 or 0.6.
    EXPECT_NEAR(min_x, expected_shift, 1e-3);
    EXPECT_NEAR(max_x, expected_shift + patch_len, 1e-3);

    // No two SPH particles may land on the same grid point after the second move.
    int coincident = 0;
    for (size_t i = 0; i < positions.size(); ++i) {
        for (size_t j = i + 1; j < positions.size(); ++j) {
            const double dx = static_cast<double>(positions[i].x) - static_cast<double>(positions[j].x);
            const double dy = static_cast<double>(positions[i].y) - static_cast<double>(positions[j].y);
            const double dz = static_cast<double>(positions[i].z) - static_cast<double>(positions[j].z);
            if (dx * dx + dy * dy + dz * dz < (0.25 * spacing) * (0.25 * spacing)) {
                coincident++;
            }
        }
    }
    EXPECT_EQ(coincident, 0) << "Found " << coincident << " coincident SPH particle pairs after 2 patch shifts";
}
