// =============================================================================
// PROJECT CHRONO - http://projectchrono.org
//
// Copyright (c) 2025 projectchrono.org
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
// Device ulities for moving SPH particles and BCE markers external to the solver
//
// =============================================================================

////#define DEBUG_LOG

#include <cmath>
#include <cstdio>

#include <thrust/device_vector.h>
#include <thrust/execution_policy.h>
#include <thrust/host_vector.h>
#include <thrust/iterator/counting_iterator.h>
#include <thrust/iterator/constant_iterator.h>
#include <thrust/sort.h>
#include <thrust/reduce.h>
#include <thrust/count.h>
#include <thrust/copy.h>
#include <thrust/fill.h>
#include <thrust/gather.h>
#include <thrust/for_each.h>
#include <thrust/functional.h>
#include <thrust/transform.h>
#include <thrust/partition.h>
#include <thrust/zip_function.h>

#include "chrono/utils/ChUtils.h"

#include "chrono_fsi/sph/physics/SphDataManager.cuh"
#include "chrono_fsi/sph/physics/SphParticleRelocator.cuh"
#include "chrono_fsi/sph/utils/SphUtilsDevice.cuh"

namespace chrono {
namespace fsi {
namespace sph {

SphParticleRelocator::SphParticleRelocator(FsiDataManager& data_mgr, const DefaultProperties& props, MccPressureCallback mcc_pressure)
    : m_data_mgr(data_mgr), m_props(props), m_mcc_pressure(std::move(mcc_pressure)) {}

bool SphParticleRelocator::RelocatesMcc(MarkerType type) const {
    return type == MarkerType::SPH_PARTICLE && m_data_mgr.paramsH->physics_problem == PhysicsProblem::CRM &&
           m_data_mgr.paramsH->rheology_model_crm == RheologyCRM::MCC;
}

Real3 SphParticleRelocator::InitialCamClayState(Real3 pos) const {
    // Match the default ParticlePropertiesCallback when no profile is configured.
    auto [pressure, pc] = m_mcc_pressure ? m_mcc_pressure(pos) : std::make_pair(Real(1000), Real(1.01) * Real(1000));
    ChAssertAlways(std::isfinite(pressure) && std::isfinite(pc) && pressure > 0 && pc >= pressure);
    const Real3 state = m_data_mgr.InitialCamClayState(pressure, pc);
    ChAssertAlways(std::isfinite(state.z));
    return state;
}

// Relocation function to shift marker position by a given vector.
// Implements a Thrust unary function to be used with thrust::for_each.
struct shift_op {
    shift_op(const Real3& shift, const SphParticleRelocator::DefaultProperties& props, const Real3* initial = nullptr)
        : s(shift), p(props), mcc(initial) {}

    template <typename T>
    __device__ void operator()(const T& t) const {
        auto a = thrust::get<1>(t);
        // Modify position
        Real4 posw = thrust::get<0>(a);
        Real3 pos = mR3(posw);
        pos += s;
        thrust::get<0>(a) = mR4(pos, posw.w);

        // Reset all other marker properties
        Real3 zero = mR3(0);
        thrust::get<1>(a) = zero;                                        // velocity
        thrust::get<2>(a) = mR4(p.rho0, 0, p.mu0, thrust::get<2>(a).w);  // rho, pres, mu, type
        thrust::get<3>(a) = zero;                                        // tau diagonal
        thrust::get<4>(a) = zero;                                        // tau off-diagonal
        thrust::get<5>(a) = mcc ? mcc[thrust::get<0>(t)] : zero;           // pc, ev, sv
    }

    Real3 s;
    SphParticleRelocator::DefaultProperties p;
    const Real3* mcc;
};

void SphParticleRelocator::Shift(MarkerType type, const Real3& shift) {
    // Get start and end indices in marker data vectors based on specified type
    int start_idx = 0;
    int end_idx = 0;
    switch (type) {
        case MarkerType::BCE_WALL:
            start_idx = (int)m_data_mgr.countersH->startBoundaryMarkers;
            end_idx = start_idx + (int)m_data_mgr.countersH->numBoundaryMarkers;
            break;
        case MarkerType::SPH_PARTICLE:
            start_idx = 0;
            end_idx = start_idx + (int)m_data_mgr.countersH->numFluidMarkers;
            break;
    }

    // A configured particle callback runs on the host.
    thrust::device_vector<Real3> states;
    if (RelocatesMcc(type)) {
        const auto& pos = m_data_mgr.sphMarkers_D->posRadD;
        thrust::host_vector<Real4> positions(pos.begin() + start_idx, pos.begin() + end_idx);
        thrust::host_vector<Real3> initial(positions.size());
        for (size_t i = 0; i < positions.size(); ++i)
            initial[i] = InitialCamClayState(mR3(positions[i]) + shift);
        states = initial;
    }
    auto data = m_data_mgr.sphMarkers_D->iterator(start_idx);
    auto first = thrust::make_zip_iterator(thrust::make_tuple(thrust::counting_iterator<int>(0), data));
    thrust::for_each(first, first + (end_idx - start_idx), shift_op(shift, m_props, thrust::raw_pointer_cast(states.data())));
}

// Selector function to find particles in a given AABB.
// Implements a Thrust predicate to be used with thrust::transform_if or thrust::partition.
struct inaabb_op {
    inaabb_op(const RealAABB& aabb_src) : aabb(aabb_src) {}

    template <typename T>
    __device__ bool operator()(const T& a) const {
        Real4 posw = thrust::get<0>(a);
        Real3 pos = mR3(posw);
        if (pos.x < aabb.min.x || pos.x > aabb.max.x)
            return false;
        if (pos.y < aabb.min.y || pos.y > aabb.max.y)
            return false;
        if (pos.z < aabb.min.z || pos.z > aabb.max.z)
            return false;
        return true;
    }

    RealAABB aabb;
};

// Relocation function to move particles to a given integer AABB.
// Implements a Thrust unary function to be used with thrust::for_each.
// Operates on a tuple {index, data_tuple}.
struct togrid_op {
    togrid_op(const IntAABB& aabb_dest, Real spacing, const SphParticleRelocator::DefaultProperties& props, const Real3* initial = nullptr)
        : aabb(aabb_dest), delta(spacing), p(props), mcc(initial) {}

    __host__ __device__ Real3 position(int index) const {
        // Convert the linear index to a grid point in the destination box.
        int idx = index;
        auto dim = aabb.max - aabb.min;
        int x = idx % (dim.x + 1);
        idx /= (dim.x + 1);
        int y = idx % (dim.y + 1);
        idx /= (dim.y + 1);
        int z = idx;

        return mR3(delta * (x + aabb.min.x), delta * (y + aabb.min.y), delta * (z + aabb.min.z));
    }

    template <typename T>
    __device__ T operator()(const T& t) const {
        int index = thrust::get<0>(t);
        auto a = thrust::get<1>(t);

        // Modify marker position in real coordinates (preserve marker type)
        auto w = thrust::get<0>(a).w;
        thrust::get<0>(a) = mR4(position(index), w);

        // Reset all other marker properties
        Real3 zero = mR3(0);
        thrust::get<1>(a) = zero;                                        // velocity
        thrust::get<2>(a) = mR4(p.rho0, 0, p.mu0, thrust::get<2>(a).w);  // rho, pres, mu, type
        thrust::get<3>(a) = zero;                                        // tau diagonal
        thrust::get<4>(a) = zero;                                        // tau off-diagonal
        thrust::get<5>(a) = mcc ? mcc[index] : zero;                       // pc, ev, sv

        return t;
    }

    IntAABB aabb;
    Real delta;
    SphParticleRelocator::DefaultProperties p;
    const Real3* mcc;
};

void SphParticleRelocator::MoveAABB2AABB(MarkerType type, const RealAABB& aabb_src, const IntAABB& aabb_dest, Real spacing) {
    // Get start and end indices in marker data vectors based on specified type
    int start_idx = 0;
    int end_idx = 0;
    switch (type) {
        case MarkerType::BCE_WALL:
            start_idx = (int)m_data_mgr.countersH->startBoundaryMarkers;
            end_idx = start_idx + (int)m_data_mgr.countersH->numBoundaryMarkers;
            break;
        case MarkerType::SPH_PARTICLE:
            start_idx = 0;
            end_idx = start_idx + (int)m_data_mgr.countersH->numFluidMarkers;
            break;
    }

    const inaabb_op inside(aabb_src);
    auto data_first = m_data_mgr.sphMarkers_D->iterator(start_idx);
    auto data_end = m_data_mgr.sphMarkers_D->iterator(end_idx);
    thrust::device_vector<Real3> states;
    if (RelocatesMcc(type)) {
        const auto count = thrust::count_if(data_first, data_end, inside);
        const togrid_op destination(aabb_dest, spacing, m_props);
        thrust::host_vector<Real3> initial(count);
        for (int i = 0; i < count; ++i)
            initial[i] = InitialCamClayState(destination.position(i));
        states = initial;
    }
    // Partition only after the callback succeeds for every destination.
    auto middle = thrust::partition(data_first, data_end, inside);
    auto n_move = (int)(middle - data_first);

    ChDebugLog("Num candidate markers: " << m_data_mgr.sphMarkers_D->iterator(end_idx) - m_data_mgr.sphMarkers_D->iterator(start_idx));
    ChDebugLog("Num moved markers:     " << n_move);

    // Relocate markers based on their index
    thrust::counting_iterator<uint> idx_first(0);
    thrust::counting_iterator<uint> idx_last = idx_first + n_move;

    thrust::for_each(thrust::make_zip_iterator(thrust::make_tuple(idx_first, data_first)), thrust::make_zip_iterator(thrust::make_tuple(idx_last, middle)),
                     togrid_op(aabb_dest, spacing, m_props, thrust::raw_pointer_cast(states.data())));
}

}  // namespace sph
}  // end namespace fsi
}  // end namespace chrono
