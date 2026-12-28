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
// Authors: Alessandro Tasora
// =============================================================================

#include <algorithm>
#include <stdexcept>

#include "chrono_modal/ChCmsDamping.h"
#include "chrono_modal/ChCmsAssembly.h"
#include "chrono/physics/ChSystem.h"
#include "chrono/fea/ChNodeFEAxyz.h"
#include "chrono/fea/ChNodeFEAxyzrot.h"

namespace chrono {

using namespace fea;

namespace modal {

ChCmsDampingReductionR::ChCmsDampingReductionR(ChCmsAssembly& massembly) : m_from_assembly(true) {
    massembly.GetSubassemblyMatrices(nullptr, &m_full_R, nullptr, nullptr);
}

void ChCmsDampingFactorRmm::ComputeR(ChCmsAssembly& assembly,
                                     const ChMatrixDynamic<>& modal_M,
                                     const ChMatrixDynamic<>& modal_K,
                                     const ChMatrixDynamic<>& Psi,
                                     ChMatrixDynamic<>& modal_R) const {
    const Eigen::Index boundary = assembly.GetNumCoordinatesVelBoundary();
    const auto& frequencies = assembly.GetUndampedFrequencies();
    const Eigen::Index dynamic = assembly.GetNumCoordinatesModal() - (assembly.IsUsingStaticCorrection() ? 1 : 0);
    if (dynamic < 0 || frequencies.size() < dynamic || modal_M.rows() < boundary + dynamic ||
        modal_M.rows() != modal_M.cols())
        throw std::invalid_argument("Inconsistent modal mass or dynamic frequency count");

    // Static correction has no natural frequency. Leave its row and column zero.
    modal_R.setZero(modal_M.rows(), modal_M.cols());
    if (m_damping_factors.size() == 0)
        return;
    for (Eigen::Index i = 0; i < dynamic; ++i) {
        const double ratio = m_damping_factors(std::min(i, m_damping_factors.size() - 1));
        modal_R(boundary + i, boundary + i) = 2 * (CH_2PI * frequencies(i) * ratio);
    }
}

void ChCmsDampingReductionR::CheckSize(Eigen::Index n) const {
    if (m_full_R.rows() != n || m_full_R.cols() != n)
        throw std::invalid_argument("CMS damping must be square on the full velocity coordinates");
}

ChSparseMatrix ChCmsDampingReductionR::LocalMatrix(const ChCmsAssembly& assembly) const {
    if (!m_from_assembly)
        return m_full_R;
    const auto L = assembly.FullVelocityTransform();
    return L.transpose() * m_full_R * L;
}

void ChCmsDampingReductionR::ComputeR(ChCmsAssembly& assembly,
                                      const ChMatrixDynamic<>& modal_M,
                                      const ChMatrixDynamic<>& modal_K,
                                      const ChMatrixDynamic<>& Psi,
                                      ChMatrixDynamic<>& modal_R) const {
    const Eigen::Index n = assembly.GetNumCoordinatesVelBoundary() + assembly.GetNumCoordinatesVelInternal();
    CheckSize(n);
    if (Psi.rows() < n || Psi.cols() != modal_M.cols())
        throw std::invalid_argument("CMS projection must include the full velocity coordinates");

    // The remaining rows of Psi transform internal constraint multipliers.
    const auto velocities = Psi.topRows(n);
    if (m_from_assembly)
        modal_R = velocities.transpose() * (LocalMatrix(assembly) * velocities);
    else
        modal_R = velocities.transpose() * (m_full_R * velocities);
}

void ChCmsDampingFactorRayleigh::ComputeR(ChCmsAssembly& assembly,
                                          const ChMatrixDynamic<>& modal_M,
                                          const ChMatrixDynamic<>& modal_K,
                                          const ChMatrixDynamic<>& Psi,
                                          ChMatrixDynamic<>& modal_R) const {
    // For the Rmm block: inherit parent function
    ChCmsDampingFactorRmm::ComputeR(assembly, modal_M, modal_K, Psi, modal_R);

    // For the Rbb block:
    int n_bou_coords = assembly.GetNumCoordinatesVelBoundary();

    modal_R.block(0, 0, n_bou_coords, n_bou_coords) = m_alpha * modal_M.block(0, 0, n_bou_coords, n_bou_coords) + m_beta * modal_K.block(0, 0, n_bou_coords, n_bou_coords);
}

}  // end namespace modal

}  // end namespace chrono