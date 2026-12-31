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
// Unit tests for SphParticleRelocator::Shift and MoveAABB2AABB (#1001):
//   Relocated markers must reset pcEvSv alongside velocity, rho/pres/mu, and
//   stress tensors, while unmoved markers keep their existing pcEvSv state.
//
// =============================================================================

#include "gtest/gtest.h"

#include "chrono_fsi/sph/physics/SphDataManager.cuh"
#include "chrono_fsi/sph/physics/SphParticleRelocator.cuh"

using namespace chrono;
using namespace chrono::fsi::sph;

TEST(SphParticleRelocator, ResetsPcEvSvOnShiftAndMove) {
    auto params = chrono_types::make_shared<ChFsiParamsSPH>();
    params->physics_problem = PhysicsProblem::CRM;
    params->rheology_model_crm = RheologyCRM::MCC;
    params->rho0 = Real(1700.0);
    params->mu0 = Real(0.0);

    FsiDataManager data(params);
    auto& c = *data.countersH;
    c = {};
    c.numFluidMarkers = 4;
    c.numAllMarkers = 4;
    data.sphMarkers_D->resize(4);

    const Real3 stale_pc = mR3(Real(5000.0), Real(0.25), Real(1.8));
    thrust::host_vector<Real4> pos_h = {
        mR4(Real(0.0), Real(0.0), Real(0.0), Real(0.1)),
        mR4(Real(0.1), Real(0.0), Real(0.0), Real(0.1)),
        mR4(Real(0.5), Real(0.0), Real(0.0), Real(0.1)),
        mR4(Real(0.6), Real(0.0), Real(0.0), Real(0.1)),
    };
    thrust::host_vector<Real3> vel_h(4, mR3(Real(1.0), Real(-2.0), Real(3.0)));
    thrust::host_vector<Real4> rpm_h(4, mR4(Real(1800.0), Real(250.0), Real(1.0), Real(-1.0)));
    thrust::host_vector<Real3> tau_d_h(4, mR3(Real(-100.0), Real(-100.0), Real(-100.0)));
    thrust::host_vector<Real3> tau_o_h(4, mR3(Real(10.0), Real(20.0), Real(30.0)));
    thrust::host_vector<Real3> pc_h(4, stale_pc);

    data.sphMarkers_D->posRadD = pos_h;
    data.sphMarkers_D->velMasD = vel_h;
    data.sphMarkers_D->rhoPresMuD = rpm_h;
    data.sphMarkers_D->tauXxYyZzD = tau_d_h;
    data.sphMarkers_D->tauXyXzYzD = tau_o_h;
    data.sphMarkers_D->pcEvSvD = pc_h;

    SphParticleRelocator::DefaultProperties props{Real(1700.0), Real(0.0)};
    SphParticleRelocator relocator(data, props);

    // 1. Shift must reset pcEvSv (as well as velocity and stress) for every shifted marker.
    relocator.Shift(MarkerType::SPH_PARTICLE, mR3(Real(1.0), Real(0.0), Real(0.0)));

    thrust::host_vector<Real3> pc_after_shift = data.sphMarkers_D->pcEvSvD;
    for (int i = 0; i < 4; ++i) {
        EXPECT_FLOAT_EQ(static_cast<float>(pc_after_shift[i].x), 0.0f) << "Shift marker " << i;
        EXPECT_FLOAT_EQ(static_cast<float>(pc_after_shift[i].y), 0.0f) << "Shift marker " << i;
        EXPECT_FLOAT_EQ(static_cast<float>(pc_after_shift[i].z), 0.0f) << "Shift marker " << i;
    }

    // 2. MoveAABB2AABB must reset pcEvSv on relocated markers and preserve it on unmoved markers.
    data.sphMarkers_D->posRadD = pos_h;
    data.sphMarkers_D->velMasD = vel_h;
    data.sphMarkers_D->rhoPresMuD = rpm_h;
    data.sphMarkers_D->tauXxYyZzD = tau_d_h;
    data.sphMarkers_D->tauXyXzYzD = tau_o_h;
    data.sphMarkers_D->pcEvSvD = pc_h;

    RealAABB aabb_src{mR3(Real(-0.05), Real(-0.05), Real(-0.05)), mR3(Real(0.15), Real(0.05), Real(0.05))};
    IntAABB aabb_dest{int3{10, 0, 0}, int3{11, 0, 0}};
    relocator.MoveAABB2AABB(MarkerType::SPH_PARTICLE, aabb_src, aabb_dest, Real(0.1));

    thrust::host_vector<Real3> pc_after_move = data.sphMarkers_D->pcEvSvD;
    // Partition moves the 2 markers inside aabb_src to indices [0, 2) and leaves the other 2 in [2, 4).
    for (int i = 0; i < 2; ++i) {
        EXPECT_FLOAT_EQ(static_cast<float>(pc_after_move[i].x), 0.0f) << "Moved marker " << i;
        EXPECT_FLOAT_EQ(static_cast<float>(pc_after_move[i].y), 0.0f) << "Moved marker " << i;
        EXPECT_FLOAT_EQ(static_cast<float>(pc_after_move[i].z), 0.0f) << "Moved marker " << i;
    }
    for (int i = 2; i < 4; ++i) {
        EXPECT_FLOAT_EQ(static_cast<float>(pc_after_move[i].x), static_cast<float>(stale_pc.x)) << "Unmoved marker " << i;
        EXPECT_FLOAT_EQ(static_cast<float>(pc_after_move[i].y), static_cast<float>(stale_pc.y)) << "Unmoved marker " << i;
        EXPECT_FLOAT_EQ(static_cast<float>(pc_after_move[i].z), static_cast<float>(stale_pc.z)) << "Unmoved marker " << i;
    }
}
