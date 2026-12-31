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
// Unit test for SphFluidDynamics RK2 MCC volumetric strain-rate propagation
// (#1002):
//   Starting from rest under gravity, stage 1 sees zero velocity gradient
//   (Ev == 0), while stage 2 (midpoint K1) sees non-zero compression against
//   the floor (Ev != 0). RK2 must propagate stage 2's midpoint volumetric
//   strain rate into y before EulerStep(y, h), so after step 1 Ev is non-zero
//   and specific volume Sv updates consistently with Ev.
//
// =============================================================================

#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "gtest/gtest.h"

#include "chrono/physics/ChSystemSMC.h"
#include "chrono_fsi/sph/ChFsiProblemSPH.h"

using namespace chrono;
using namespace chrono::fsi;
using namespace chrono::fsi::sph;

namespace {

struct PcEvSvRow {
    double pc;
    double ev;
    double sv;
};

std::vector<PcEvSvRow> ReadCrmFullPcEvSv(const std::filesystem::path& csv_path, size_t expected_rows) {
    // saveParticleDataCRM writes CSV files asynchronously on a detached thread.
    for (int attempt = 0; attempt < 1000; ++attempt) {
        std::ifstream in(csv_path);
        if (in.is_open()) {
            std::string line;
            std::getline(in, line);  // header
            std::vector<PcEvSvRow> rows;
            while (std::getline(in, line)) {
                if (line.empty())
                    continue;
                std::vector<double> cols;
                std::stringstream ss(line);
                std::string item;
                while (std::getline(ss, item, ',')) {
                    cols.push_back(std::stod(item));
                }
                if (cols.size() >= 19u) {
                    rows.push_back({cols[16], cols[17], cols[18]});
                }
            }
            if (rows.size() == expected_rows) {
                return rows;
            }
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    ADD_FAILURE() << "Timed out waiting for " << expected_rows << " rows in " << csv_path;
    return {};
}

}  // namespace

TEST(SphFluidDynamicsRK2MCC, PropagatesMidpointVolumetricStrainRate) {
    const double spacing = 0.02;
    const double bx = 0.16;
    const double by = 0.16;
    const double bz = 0.10;
    const double dt = 5e-4;

    ChSystemSMC sysMBS;
    ChFsiProblemCartesian fsi(spacing, &sysMBS);
    fsi.SetVerbose(false);
    fsi.SetGravitationalAcceleration(ChVector3d(0, 0, -98.1));
    sysMBS.SetGravitationalAcceleration(ChVector3d(0, 0, -98.1));

    ChFsiFluidSystemSPH::SoilProperties mat_props;
    mat_props.density = 1700.0;
    mat_props.Young_modulus = 1e6;
    mat_props.Poisson_ratio = 0.3;
    mat_props.mu_I0 = 0.04;
    mat_props.mu_fric_s = 0.8;
    mat_props.mu_fric_2 = 0.8;
    mat_props.average_diam = 0.005;
    mat_props.cohesion_coeff = 0.0;
    mat_props.rheology_model = RheologyCRM::MCC;
    mat_props.mcc_M = 1.2;
    mat_props.mcc_kappa = 0.01;
    mat_props.mcc_lambda = 0.1;
    mat_props.mcc_v_lambda = 2.0;
    fsi.SetCrmSPH(mat_props);

    ChFsiFluidSystemSPH::SPHParameters sph_params;
    sph_params.integration_scheme = IntegrationScheme::RK2;
    sph_params.initial_spacing = spacing;
    sph_params.d0_multiplier = 1.0;
    sph_params.artificial_viscosity = 0.5;
    sph_params.viscosity_method = ViscosityMethod::ARTIFICIAL_BILATERAL;
    sph_params.boundary_method = BoundaryMethod::ADAMI;
    fsi.SetSPHParameters(sph_params);

    fsi.SetStepSizeCFD(dt);
    fsi.SetStepsizeMBD(dt);
    fsi.SetOutputLevel(OutputLevel::CRM_FULL);

    fsi.RegisterParticlePropertiesCallback(chrono_types::make_shared<DepthPressurePropertiesCallback>(bz));
    fsi.Construct(ChVector3d(bx, by, bz), ChVector3d(0, 0, 0), BoxSide::ALL & ~BoxSide::Z_POS);
    fsi.Initialize();

    auto out_dir = std::filesystem::temp_directory_path() / "utest_fsi_sph_rk2_mcc_strain_rate";
    std::filesystem::remove_all(out_dir);
    std::filesystem::create_directories(out_dir);

    const size_t num_fluid = fsi.GetNumSPHParticles();
    ASSERT_GT(num_fluid, 0u);

    // Frame 0: before step 1 (all particles at rest, Ev == 0).
    fsi.SaveOutputData(0.0, out_dir.string(), out_dir.string());
    auto before = ReadCrmFullPcEvSv(out_dir / "fluid0.csv", num_fluid);
    ASSERT_EQ(before.size(), num_fluid);

    // Advance one RK2 step.
    fsi.DoStepDynamics(dt);

    // Frame 1: after step 1.
    fsi.SaveOutputData(dt, out_dir.string(), out_dir.string());
    auto after = ReadCrmFullPcEvSv(out_dir / "fluid1.csv", num_fluid);
    std::filesystem::remove_all(out_dir);

    ASSERT_EQ(before.size(), after.size());

    int nonzero_ev_count = 0;
    int sv_changed_count = 0;
    for (size_t i = 0; i < before.size(); ++i) {
        if (std::abs(after[i].ev) > 1e-4) {
            nonzero_ev_count++;
            const double expected_sv = std::max(1.0, before[i].sv * (1.0 - after[i].ev * dt));
            EXPECT_NEAR(after[i].sv, expected_sv, 1e-5 * std::max(1.0, expected_sv)) << "Particle " << i;
        }
        if (std::abs(after[i].sv - before[i].sv) > 1e-5) {
            sv_changed_count++;
        }
    }

    EXPECT_GT(nonzero_ev_count, 0) << "Expected non-zero midpoint volumetric strain rate after RK2 step 1";
    EXPECT_GT(sv_changed_count, 0) << "Expected MCC specific volume Sv to update on RK2 step 1";
}
