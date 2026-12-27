// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! The straight-segment layouts of `ChBuilderBeam.h`: the nodes and element
//! connectivity that `ChBuilderBeamEuler` (from an existing node to a point),
//! `ChBuilderBeamTaperedTimoshenko`, `ChBuilderBeamTaperedTimoshenkoFPM` and
//! `ChBuilderCableANCF` create.
//!
//! A builder here returns the layout (`GetLastBeamNodes`,
//! `GetLastBeamElements`) instead of inserting elements into a mesh: the
//! elements of `crate::beam` take node positions and frames explicitly. Node
//! `i` lies at `A + (B - A) i / N`.
mod extruder;
pub use extruder::{
    BeamExtruder, ExtrudedElement, ExtrudedNode, ExtrudedSection, ExtruderMotor, Extrusion,
    MeshExtruder, MAX_NODES, MAX_ORDER,
};

use crate::{
    ancf_core::chrono_normalized,
    basis::Basis3,
    math::{Quat, Vec3},
};

/// The most elements of one built segment.
pub const MAX_ELEMENTS: usize = 4096;
/// The most `nodes` or `node_nbrs` lists that the WebAssembly and
/// JavaScript forms of [`CableSegment::connect`] take, so that one call
/// stays far below 96 MiB.
pub const MAX_LISTS: usize = 1 << 18;
/// The most entries over the `nodes` and `node_nbrs` lists of those forms.
pub const MAX_LIST_ENTRIES: usize = 1 << 20;

/// An end of a segment.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum End {
    /// A point at which the builder creates a node.
    Point(Vec3),
    /// An existing node with its position and rotation.
    Node { position: Vec3, rotation: Quat },
}

impl End {
    fn position(self) -> Vec3 {
        match self {
            End::Point(p) | End::Node { position: p, .. } => p,
        }
    }

    fn finite(self) -> bool {
        match self {
            End::Point(p) => p.is_finite(),
            End::Node { position, rotation } => position.is_finite() && rotation.is_finite(),
        }
    }
}

/// A node of a frame segment: an existing end keeps its own rotation.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FrameNode {
    pub position: Vec3,
    pub rotation: Quat,
    /// Whether the builder created the node (`mesh->AddNode`).
    pub created: bool,
}

/// A segment of beam elements on `ChNodeFEAxyzrot` nodes.
#[derive(Clone, Debug, PartialEq)]
pub struct FrameSegment {
    /// `GetLastBeamNodes`: the N + 1 nodes from A to B.
    pub nodes: Vec<FrameNode>,
    /// `GetLastBeamElements`: the node pair of each element.
    pub elements: Vec<[usize; 2]>,
    /// `SetNodeAreferenceRot` and `SetNodeBreferenceRot` of each element:
    /// the node rotations in the beam frame. The builders from two points
    /// leave them at identity.
    pub reference_rotations: Vec<[Quat; 2]>,
    /// The beam frame `SetFromAxisX(B - A, Ydir)`.
    pub rotation: Quat,
}

/// `BuildBeam(mesh, section, N, A, B, Ydir)` from two points, from two
/// nodes, or from a node to a point (`ChBuilderBeamEuler`,
/// `ChBuilderBeamTaperedTimoshenko`, `ChBuilderBeamTaperedTimoshenkoFPM`).
/// `None` for no elements, more than [MAX_ELEMENTS], non-finite input, an
/// existing node only at B (no C++ overload), or a beam frame that
/// `SetFromAxisX` cannot make orthonormal. An up direction parallel to
/// `B - A` takes the fallback axis of `SetFromAxisX`, as in C++.
pub fn frame_segment(n: usize, a: End, b: End, ydir: Vec3) -> Option<FrameSegment> {
    if n == 0 || n > MAX_ELEMENTS || !a.finite() || !b.finite() || !ydir.is_finite() {
        return None;
    }
    if matches!((a, b), (End::Point(_), End::Node { .. })) {
        return None;
    }
    let (pa, pb) = (a.position(), b.position());
    let rotation = Basis3::from_axis_x(pb - pa, Some(ydir))?.quaternion();
    let mut nodes = Vec::with_capacity(n + 1);
    for i in 0..=n {
        let end = match (i, a, b) {
            (0, End::Node { position, rotation }, _) => Some((position, rotation)),
            (i, _, End::Node { position, rotation }) if i == n => Some((position, rotation)),
            _ => None,
        };
        nodes.push(match end {
            Some((position, rotation)) => FrameNode {
                position,
                rotation,
                created: false,
            },
            None => {
                let eta = i as f64 / n as f64;
                FrameNode {
                    position: pa + (pb - pa) * eta,
                    rotation,
                    created: true,
                }
            }
        });
    }
    let elements: Vec<[usize; 2]> = (1..=n).map(|i| [i - 1, i]).collect();
    let from_node = matches!(a, End::Node { .. });
    let reference_rotations = elements
        .iter()
        .map(|&[i, j]| {
            let local = |k: usize| rotation.conjugate() * nodes[k].rotation;
            if from_node {
                [local(i), local(j)]
            } else {
                [Quat::IDENTITY; 2]
            }
        })
        .collect();
    Some(FrameSegment {
        nodes,
        elements,
        reference_rotations,
        rotation,
    })
}

/// A segment of `ChElementCableANCF` elements on `ChNodeFEAxyzD` nodes.
#[derive(Clone, Debug, PartialEq)]
pub struct CableSegment {
    /// `GetLastBeamNodes`: the N + 1 node positions from A to B.
    pub positions: Vec<Vec3>,
    /// The slope of every node: `B - A` normalized as `ChVector3::Normalize`.
    pub direction: Vec3,
    /// `GetLastBeamElements`: the node pair of each element.
    pub elements: Vec<[usize; 2]>,
    /// `SetRestLength` of the connectivity builder: `|(B - A) / N|`.
    pub rest_length: f64,
}

/// `ChBuilderCableANCF::BuildBeam(mesh, section, N, A, B)`. `None` for no
/// elements, more than [MAX_ELEMENTS] or non-finite points.
pub fn cable_segment(n: usize, a: Vec3, b: Vec3) -> Option<CableSegment> {
    if n == 0 || n > MAX_ELEMENTS || !a.is_finite() || !b.is_finite() {
        return None;
    }
    let positions = (0..=n)
        .map(|i| a + (b - a) * (i as f64 / n as f64))
        .collect();
    // ChVector3::operator/ scales by the reciprocal.
    let rest_length = ((b - a) * (1. / n as f64)).norm_squared().sqrt();
    Some(CableSegment {
        positions,
        direction: chrono_normalized(b - a),
        elements: (1..=n).map(|i| [i - 1, i]).collect(),
        rest_length,
    })
}

impl CableSegment {
    /// The connectivity of `BuildBeam(mesh, section, N, A, B, nodes,
    /// node_nbrs)`: append the mesh node indices of each new element to
    /// `nodes`, and each new element index to the neighbour lists of its two
    /// nodes, after growing `node_nbrs` by N + 1 lists. `first` is the mesh
    /// index of node A (the node count of the mesh before the call). `None`,
    /// with both lists unchanged, when `first` exceeds the length of
    /// `node_nbrs` (C++ writes past the lists) or the indices overflow.
    pub fn connect(
        &self,
        first: usize,
        nodes: &mut Vec<Vec<usize>>,
        node_nbrs: &mut Vec<Vec<usize>>,
    ) -> Option<()> {
        let n = self.elements.len();
        let (count, grown) = (nodes.len(), node_nbrs.len().checked_add(n + 1)?);
        if first > node_nbrs.len() || first.checked_add(n)? >= grown {
            return None;
        }
        node_nbrs.resize(grown, Vec::new());
        for (i, &[p, q]) in self.elements.iter().enumerate() {
            nodes.push(vec![first + p, first + q]);
            node_nbrs[first + p].push(count + i);
            node_nbrs[first + q].push(count + i);
        }
        Some(())
    }
}
