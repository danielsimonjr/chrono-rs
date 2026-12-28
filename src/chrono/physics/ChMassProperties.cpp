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
// Authors: Radu Serban
// =============================================================================

#include "chrono/physics/ChMassProperties.h"

namespace chrono {

ChMassProperties::ChMassProperties() : mass(0) {}

ChMassProperties::ChMassProperties(double mass, const ChVector3d& com, const ChMatrix33d& inertia) : mass(mass), com(com), inertia(inertia) {}

ChMassProperties::ChMassProperties(double mass, const ChVector3d& com, const ChVector3d& inertia_diag, const ChVector3d& inertia_offdiag) : mass(mass), com(com) {
    inertia(0, 0) = inertia_diag.x();
    inertia(1, 1) = inertia_diag.y();
    inertia(2, 2) = inertia_diag.z();

    inertia(0, 1) = inertia_offdiag.x();
    inertia(0, 2) = inertia_offdiag.y();
    inertia(1, 2) = inertia_offdiag.z();

    inertia(1, 0) = inertia_offdiag.x();
    inertia(2, 0) = inertia_offdiag.y();
    inertia(2, 1) = inertia_offdiag.z();
}

void ChInertiaUtils::InertiaFromCluster(const std::vector<ChVector3d>& positions,
                                        const std::vector<ChMatrix33d>& rotations,
                                        const std::vector<ChMatrix33d>& Jlocal,
                                        const std::vector<double>& masses,
                                        ChMatrix33d& totJ,
                                        double& totmass,
                                        ChVector3d& barycenter) {
    assert(positions.size() == Jlocal.size());
    assert(positions.size() == masses.size());

    totmass = 0;
    totJ.setZero();
    barycenter = VNULL;

    // Compute tot mass and barycenter position
    for (unsigned int i = 0; i < positions.size(); ++i) {
        barycenter = (barycenter * totmass + positions[i] * masses[i]) / (totmass + masses[i]);
        totmass += masses[i];
    }

    // Compute inertia
    for (unsigned int i = 0; i < positions.size(); ++i) {
        // rotate ith tensor in absolute space
        const ChMatrix33d absJ = RotateInertia(Jlocal[i], rotations[i]);
        totJ += TranslateInertia(absJ, positions[i] - barycenter, masses[i]);
    }
}

void ChInertiaUtils::RotateInertia(const ChMatrix33d& inertiaIn, const ChMatrix33d& R, ChMatrix33d& inertiaOut) {
    ChMatrix33d Rt = R;
    Rt.transposeInPlace();
    inertiaOut = R * inertiaIn * Rt;
}

ChMatrix33d ChInertiaUtils::RotateInertia(const ChMatrix33d& inertiaIn, const ChMatrix33d& R) {
    ChMatrix33d inertiaOut;
    RotateInertia(inertiaIn, R, inertiaOut);
    return inertiaOut;
}

void ChInertiaUtils::TranslateInertia(const ChMatrix33d& inertiaIn, const ChVector3d& dist, double mass, ChMatrix33d& inertiaOut) {
    // Huygens-Steiner parallel axis theorem:
    // Compute the diagonal from the two perpendicular squares directly. Subtracting
    // the axial square from the squared norm can lose the entire transverse moment.
    inertiaOut = inertiaIn + CompositeInertia::InertiaShiftMatrix(dist) * mass;
    // Symmetric part
    inertiaOut(1, 0) = inertiaOut(0, 1);
    inertiaOut(2, 0) = inertiaOut(0, 2);
    inertiaOut(2, 1) = inertiaOut(1, 2);
}

ChMatrix33d ChInertiaUtils::TranslateInertia(const ChMatrix33d& inertiaIn, const ChVector3d& dist, double mass) {
    ChMatrix33d inertiaOut;
    TranslateInertia(inertiaIn, dist, mass, inertiaOut);
    return inertiaOut;
}

void ChInertiaUtils::PrincipalInertia(const ChMatrix33d& inertia, ChVector3d& principal_inertia, ChMatrix33d& principal_axes) {
    ChVectorN<double, 3> principal_I;
    inertia.SelfAdjointEigenSolve(principal_axes, principal_I);

    // Ensure the principal_axes represent a proper rotation matrix.
    // If the determinant is -1, flip the sign of one of the eigenvectors to obtain a proper rotation
    // (i.e. a transformation representing a right-handed rotation)
    if (principal_axes.determinant() < 0) {
        principal_axes.col(0) *= -1;
    }

    // Return the principal moments of inertia in a ChVector3d
    principal_inertia = principal_I;

    // Tests
    ////std::cout << "Input inertia matrix: J\n" << inertia << std::endl;
    ////std::cout << "Principal moments of inertia: I\n" << principal_I << std::endl;
    ////std::cout << "Principal axes: R\n" << principal_axes << std::endl;
    ////std::cout << "det(R) = " << principal_axes.determinant() << std::endl;
    ////std::cout << "Transform back: R * diag(I) * R'\n"
    ////          << principal_axes * ChMatrix33<>(principal_inertia) * principal_axes.transpose() << std::endl;
}

// -----------------------------------------------------------------------------

CompositeInertia::CompositeInertia() : m_mass(0) {
    m_inertia.setZero();
    m_centroidal.setZero();
}

// Utility function for calculating an inertia shift matrix from a given vector.
// This matrix is used when applying the parallel axis theorem.
ChMatrix33d CompositeInertia::InertiaShiftMatrix(const ChVector3d& v) {
    ChMatrix33d shift;
    shift(0, 0) = v.y() * v.y() + v.z() * v.z();
    shift(1, 1) = v.x() * v.x() + v.z() * v.z();
    shift(2, 2) = v.x() * v.x() + v.y() * v.y();
    shift(0, 1) = -v.x() * v.y();
    shift(1, 0) = -v.x() * v.y();
    shift(0, 2) = -v.x() * v.z();
    shift(2, 0) = -v.x() * v.z();
    shift(1, 2) = -v.y() * v.z();
    shift(2, 1) = -v.y() * v.z();

    return shift;
}

// Calculate and return the inertia tensor of the composite body, with respect to its centroidal frame.
ChMatrix33d CompositeInertia::GetInertia() const {
    return m_centroidal;
}

// Include sub-component inertia properties.
void CompositeInertia::AddComponent(const ChFramed& frame,       // centroidal frame of sub-component
                                    double mass,                 // mass of sub-component
                                    const ChMatrix33d& inertia,  // sub-component inertia tensor w.r.t. its centroidal frame
                                    bool is_void                 // indicate if sub-component represents a material void
) {
    const ChVector3d& com = frame.GetPos();
    const ChMatrix33d& A = frame.GetRotMat();

    const double sign = is_void ? -1 : +1;
    const double signed_mass = sign * mass;
    const double total = m_mass + signed_mass;
    const ChMatrix33d rotated = ChInertiaUtils::RotateInertia(inertia, A);

    // Combine about the new centroid directly. Shifting back from the reference
    // tensor would lose local moments when the assembly is far from the origin.
    const ChVector3d delta = com - m_com;
    m_centroidal += sign * rotated;
    if (m_mass != 0)
        m_centroidal += InertiaShiftMatrix(delta) * (m_mass * (signed_mass / total));

    m_inertia += sign * rotated + InertiaShiftMatrix(com) * signed_mass;
    // Start from the heavier component so the correction remains small.
    if (std::abs(signed_mass) > std::abs(m_mass))
        m_com = com - delta * (m_mass / total);
    else
        m_com += delta * (signed_mass / total);
    m_mass = total;
}

}  // end namespace chrono
