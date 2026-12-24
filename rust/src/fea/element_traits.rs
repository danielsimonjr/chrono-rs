// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! The element interfaces `ChElementTetrahedron` and `ChElementCorotational`
//! over the concrete elements of the port.
use crate::{hexa, math::Vec3, tetra10};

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
