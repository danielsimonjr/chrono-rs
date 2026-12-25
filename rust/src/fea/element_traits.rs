// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! The element interfaces `ChElementTetrahedron`, `ChElementCorotational`
//! and `ChElementBeam` over the concrete elements of the port.
use crate::{
    beam::ancf::CableElement,
    hexa,
    math::{Quat, Vec3},
    tetra10,
};

/// A 3 x 3 rotation, row major.
pub type Rotation = [[f64; 3]; 3];

/// `ChElementTetrahedron`: an element with tetrahedral shape whose four
/// corner nodes come first.
pub trait TetrahedronElement {
    /// What a node is to this element: a mesh index or a position.
    type Node;
    /// `GetTetrahedronNode(n)`: corner node `n` (0 to 3); `None` beyond.
    fn tetrahedron_node(&self, n: usize) -> Option<Self::Node>;
}

/// `ChElementCorotational`: an element with a corotated frame A of its
/// current node positions.
pub trait CorotationalElement {
    /// `UpdateRotation` (and `Rotation` of the result): A of the current
    /// positions, one per node of the element. `None` for the wrong node
    /// count, non-finite positions or a collapsed shape.
    fn update_rotation(&self, positions: &[Vec3]) -> Option<Rotation>;
}

/// The mesh index of each corner of a `ChElementTetraCorot_10`.
impl TetrahedronElement for tetra10::Element {
    type Node = usize;
    fn tetrahedron_node(&self, n: usize) -> Option<usize> {
        self.nodes[..4].get(n).copied()
    }
}

/// The reference position of each corner of a `ChElementTetraCorot_10`.
impl TetrahedronElement for tetra10::Corotational {
    type Node = Vec3;
    fn tetrahedron_node(&self, n: usize) -> Option<Vec3> {
        self.reference()[..4].get(n).copied()
    }
}

impl CorotationalElement for tetra10::Corotational {
    fn update_rotation(&self, positions: &[Vec3]) -> Option<Rotation> {
        self.rotation(positions.try_into().ok()?).ok()
    }
}

impl CorotationalElement for hexa::Element {
    fn update_rotation(&self, positions: &[Vec3]) -> Option<Rotation> {
        self.rotation(positions).ok()
    }
}

/// `ChElementBeam`: a beam element evaluated at the abscissa `eta` in
/// [-1, 1] for the node coordinates `q` (positions and slopes of the ANCF
/// cable: A, slope A, B, slope B) or their rates `v`.
pub trait BeamElement {
    /// `EvaluateSectionDisplacement`: displacement and rotation of the
    /// section, zero for the ANCF cable as in C++.
    fn section_displacement(&self, eta: f64) -> Option<[Vec3; 2]>;
    /// `EvaluateSectionFrame`: position and rotation of the section.
    fn section_frame(&self, eta: f64, q: [Vec3; 4]) -> Option<(Vec3, Quat)>;
    /// `EvaluateSectionVelocity`: the velocity of the section point.
    fn section_velocity(&self, eta: f64, v: [Vec3; 4]) -> Option<Vec3>;
    /// `EvaluateSectionStrain`: axial strain and curvature.
    fn section_strain(&self, eta: f64, q: [Vec3; 4]) -> Option<[f64; 2]>;
    /// `EvaluateSectionForceTorque`: force in N and moment in N m of the
    /// section, in the axes of the element.
    fn section_force_torque(&self, eta: f64, q: [Vec3; 4]) -> Option<[Vec3; 2]>;
    /// `GetMass`: the total mass in kg, of the reference coordinates.
    fn mass(&self) -> f64;
    /// `GetRestLength`, in m.
    fn rest_length(&self) -> f64;
    /// `SetRestLength`, in m. False, with the element unchanged, for a value
    /// that is not a usable length.
    fn set_rest_length(&mut self, length: f64) -> bool;
}

impl BeamElement for CableElement {
    fn section_displacement(&self, eta: f64) -> Option<[Vec3; 2]> {
        (-1. ..=1.).contains(&eta).then_some([Vec3::ZERO; 2])
    }
    fn section_frame(&self, eta: f64, q: [Vec3; 4]) -> Option<(Vec3, Quat)> {
        CableElement::section_frame(self, eta, q)
    }
    fn section_velocity(&self, eta: f64, v: [Vec3; 4]) -> Option<Vec3> {
        CableElement::section_velocity(self, eta, v)
    }
    fn section_strain(&self, eta: f64, q: [Vec3; 4]) -> Option<[f64; 2]> {
        CableElement::section_strain(self, eta, q)
    }
    fn section_force_torque(&self, eta: f64, q: [Vec3; 4]) -> Option<[Vec3; 2]> {
        CableElement::section_force_torque(self, eta, q, [Vec3::ZERO; 2])
    }
    fn mass(&self) -> f64 {
        self.linear_density() * CableElement::reference_length(self)
    }
    fn rest_length(&self) -> f64 {
        CableElement::rest_length(self)
    }
    fn set_rest_length(&mut self, length: f64) -> bool {
        CableElement::set_rest_length(self, length)
    }
}
