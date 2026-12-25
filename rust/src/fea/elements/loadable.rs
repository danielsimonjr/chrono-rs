// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! The node bookkeeping and the `ChLoadable` interface of the element classes of `src/chrono/fea`, written once:
//! every class gathers, increments and numbers the coordinates of its nodes in the same way and differs only in the
//! kind and the number of the nodes ([`ElementClass`]). [`ElementNodes`] borrows the nodes of one element.
//!
//! Position blocks hold 3 numbers per vector of a position node (position, then the slopes; m and dimensionless), 9
//! for a curvature node, 1 for a field node, and 7 for a frame node (position, unit quaternion with the scalar
//! first). Velocity blocks hold the rates, 6 for a frame node (velocity in the world frame, angular velocity in node
//! axes). The state blocks read every slope, also a fixed one; the increment leaves the entries of a fixed slope as
//! they are, as `NodeIntStateIncrement` does. Each call returns `None`, with the vectors unchanged, for an entry
//! outside of a vector.
//!
//! Three compiled results contradict their headers. The documented result is the default and
//! [`ElementNodes::with_compiled_quirks`] gives the compiled one:
//! - `ChElementHexaANCF_3813::LoadableStateIncrement` (ChElementHexaANCF_3813.cpp:1830) adds every node at
//!   `off_x + 3` instead of `off_x + 3 i`; the header (ChElementHexaANCF_3813.h:136) says "Increment all DOFs".
//! - `ChElementTetraCorot_4_P::GetLoadableNumCoordsPosLevel` and `...VelLevel` (ChElementTetraCorot_4.h:306, :309)
//!   return 12 for the four field values that the state blocks hold.
//! - `GetNumCoordsPosLevelActive` of the ANCF elements ("the number of active coordinates") counts the fixed slopes
//!   too, because `SetupInitial` sums `GetNumCoordsPosLevel`; the two 8-node bricks of three coordinates never set the
//!   count and return 0 (ChElementHexaANCF_3813.h:52, ChElementHexaANCF_3813_9.h:53).

use super::node::{FeaNode, NodeKind};
use super::node_rot::FeaFrameNode;

/// The C++ class of an element.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ElementClass {
    /// `ChElementCableANCF`: 2 `ChNodeFEAxyzD`.
    CableAncf,
    /// `ChElementBeamANCF_3243`: 2 `ChNodeFEAxyzDDD`.
    BeamAncf3243,
    /// `ChElementBeamANCF_3333`: 3 `ChNodeFEAxyzDD`.
    BeamAncf3333,
    /// `ChElementShellANCF_3423`: 4 `ChNodeFEAxyzD`.
    ShellAncf3423,
    /// `ChElementShellANCF_3443`: 4 `ChNodeFEAxyzDDD`.
    ShellAncf3443,
    /// `ChElementShellANCF_3833`: 8 `ChNodeFEAxyzDD`.
    ShellAncf3833,
    /// `ChElementHexaANCF_3813`: 8 `ChNodeFEAxyz`.
    HexaAncf3813,
    /// `ChElementHexaANCF_3813_9`: 8 `ChNodeFEAxyz` and a central `ChNodeFEAcurv`.
    HexaAncf3813x9,
    /// `ChElementHexaANCF_3843`: 8 `ChNodeFEAxyzDDD`.
    HexaAncf3843,
    /// `ChElementBeamEuler`: 2 `ChNodeFEAxyzrot`.
    BeamEuler,
    /// `ChElementBeamTaperedTimoshenko` and `ChElementBeamTaperedTimoshenkoFPM`: 2 `ChNodeFEAxyzrot`.
    BeamTaperedTimoshenko,
    /// `ChElementBeamIGA`: 2 or more `ChNodeFEAxyzrot`.
    BeamIga,
    /// `ChElementShellReissner4`: 4 `ChNodeFEAxyzrot`.
    ShellReissner4,
    /// `ChElementShellBST`: 3 to 6 `ChNodeFEAxyz`.
    ShellBst,
    /// `ChElementTetraCorot_4`: 4 `ChNodeFEAxyz`.
    TetraCorot4,
    /// `ChElementTetraCorot_4_P`: 4 `ChNodeFEAxyzP`.
    TetraCorot4P,
    /// `ChElementTetraCorot_10`: 10 `ChNodeFEAxyz`.
    TetraCorot10,
    /// `ChElementHexaCorot_8`: 8 `ChNodeFEAxyz`.
    HexaCorot8,
    /// `ChElementHexaCorot_20`: 20 `ChNodeFEAxyz`.
    HexaCorot20,
}

/// The most control points of a `ChElementBeamIGA` in [`ElementNodes`].
pub const MAX_IGA_NODES: usize = 64;

impl ElementClass {
    /// Every class, in the order of the declaration.
    pub const ALL: [Self; 19] = [
        Self::CableAncf,
        Self::BeamAncf3243,
        Self::BeamAncf3333,
        Self::ShellAncf3423,
        Self::ShellAncf3443,
        Self::ShellAncf3833,
        Self::HexaAncf3813,
        Self::HexaAncf3813x9,
        Self::HexaAncf3843,
        Self::BeamEuler,
        Self::BeamTaperedTimoshenko,
        Self::BeamIga,
        Self::ShellReissner4,
        Self::ShellBst,
        Self::TetraCorot4,
        Self::TetraCorot4P,
        Self::TetraCorot10,
        Self::HexaCorot8,
        Self::HexaCorot20,
    ];

    /// The least and the largest number of nodes.
    pub fn node_range(self) -> (usize, usize) {
        match self {
            Self::CableAncf
            | Self::BeamAncf3243
            | Self::BeamEuler
            | Self::BeamTaperedTimoshenko => (2, 2),
            Self::BeamAncf3333 => (3, 3),
            Self::ShellAncf3423
            | Self::ShellAncf3443
            | Self::ShellReissner4
            | Self::TetraCorot4
            | Self::TetraCorot4P => (4, 4),
            Self::ShellAncf3833 | Self::HexaAncf3813 | Self::HexaAncf3843 | Self::HexaCorot8 => {
                (8, 8)
            }
            Self::HexaAncf3813x9 => (9, 9),
            Self::TetraCorot10 => (10, 10),
            Self::HexaCorot20 => (20, 20),
            Self::ShellBst => (3, 6),
            Self::BeamIga => (2, MAX_IGA_NODES),
        }
    }

    /// The class of node `n`: the kind of a position node, or `None` for a `ChNodeFEAxyzrot`.
    pub fn node_kind(self, n: usize) -> Option<NodeKind> {
        match self {
            Self::CableAncf | Self::ShellAncf3423 => Some(NodeKind::XyzD),
            Self::BeamAncf3333 | Self::ShellAncf3833 => Some(NodeKind::XyzDD),
            Self::BeamAncf3243 | Self::ShellAncf3443 | Self::HexaAncf3843 => Some(NodeKind::XyzDDD),
            Self::HexaAncf3813x9 if n == 8 => Some(NodeKind::Curv),
            Self::TetraCorot4P => Some(NodeKind::XyzP),
            Self::BeamEuler
            | Self::BeamTaperedTimoshenko
            | Self::BeamIga
            | Self::ShellReissner4 => None,
            _ => Some(NodeKind::Xyz),
        }
    }

    /// Whether the class derives from `ChElementANCF`, whose element count of active coordinates follows the nodes.
    pub fn is_ancf(self) -> bool {
        matches!(
            self,
            Self::CableAncf
                | Self::BeamAncf3243
                | Self::BeamAncf3333
                | Self::ShellAncf3423
                | Self::ShellAncf3443
                | Self::ShellAncf3833
                | Self::HexaAncf3813
                | Self::HexaAncf3813x9
                | Self::HexaAncf3843
        )
    }
}

/// One node of an element.
#[derive(Clone, Copy, Debug)]
pub enum NodeRef<'a> {
    /// A position, field or curvature node.
    Point(&'a FeaNode),
    /// A `ChNodeFEAxyzrot`.
    Frame(&'a FeaFrameNode),
}

fn fits(s: &[f64], off: usize, n: usize) -> Option<()> {
    (off.checked_add(n)? <= s.len()).then_some(())
}

impl NodeRef<'_> {
    fn coords(self) -> (usize, usize) {
        match self {
            Self::Point(n) => (n.num_coords_pos_level(), n.num_coords_vel_level()),
            Self::Frame(_) => (7, 6),
        }
    }
    fn is_fixed(self) -> bool {
        match self {
            Self::Point(n) => n.is_fixed(),
            Self::Frame(n) => n.is_fixed(),
        }
    }
    fn offset(self) -> u32 {
        match self {
            Self::Point(n) => n.offsets().1,
            Self::Frame(n) => n.offsets().1,
        }
    }
    // Append the position block, or the rates.
    fn append(self, rate: bool, out: &mut Vec<f64>) -> Option<()> {
        match self {
            Self::Point(n) if n.kind() == NodeKind::XyzP => {
                out.push(if rate {
                    n.field_rate()
                } else {
                    n.field_value()
                });
            }
            Self::Point(n) => {
                for k in 0..n.num_blocks() {
                    let v = if rate { n.rate(k)? } else { n.value(k)? };
                    out.extend([v.x, v.y, v.z]);
                }
            }
            Self::Frame(n) => {
                let size = if rate { 6 } else { 7 };
                let at = out.len();
                out.resize(at + size, 0.);
                if rate {
                    n.loadable_get_state_block_vel_level(at, out)?;
                } else {
                    n.loadable_get_state_block_pos_level(at, out)?;
                }
            }
        }
        Some(())
    }
}

/// The nodes of one element with the counts and the `ChLoadable` interface of its class.
#[derive(Clone, Debug)]
pub struct ElementNodes<'a> {
    class: ElementClass,
    nodes: Vec<NodeRef<'a>>,
    compiled_quirks: bool,
}

impl<'a> ElementNodes<'a> {
    /// The nodes of an element of `class` in the order of `SetNodes`. `None` for a wrong number or kind of nodes.
    pub fn new(class: ElementClass, nodes: Vec<NodeRef<'a>>) -> Option<Self> {
        let (least, most) = class.node_range();
        let kinds = nodes.iter().enumerate().all(|(i, n)| {
            class.node_kind(i)
                == match n {
                    NodeRef::Point(n) => Some(n.kind()),
                    NodeRef::Frame(_) => None,
                }
        });
        ((least..=most).contains(&nodes.len()) && kinds).then_some(Self {
            class,
            nodes,
            compiled_quirks: false,
        })
    }
    /// Choose the compiled C++ results listed in the module documentation (true) or the documented ones (false, the
    /// default).
    pub fn with_compiled_quirks(mut self, on: bool) -> Self {
        self.compiled_quirks = on;
        self
    }
    /// The class of the element.
    pub fn class(&self) -> ElementClass {
        self.class
    }

    /// `GetNumNodes`.
    pub fn num_nodes(&self) -> usize {
        self.nodes.len()
    }
    /// `GetNode(n)`, also `GetNodeA`, `GetHexahedronNode` and `GetTetrahedronNode`.
    pub fn node(&self, n: usize) -> Option<NodeRef<'a>> {
        self.nodes.get(n).copied()
    }
    /// `GetNumCoordsPosLevel`: the coordinates of the element vectors, which count a rotation as 3.
    pub fn num_coords_pos_level(&self) -> usize {
        self.nodes.iter().map(|n| n.coords().1).sum()
    }
    /// `GetNumCoordsPosLevelActive`: the coordinates of an ANCF element without the fixed ones, all coordinates of
    /// the other classes.
    pub fn num_coords_pos_level_active(&self) -> usize {
        match self.class {
            ElementClass::HexaAncf3813 | ElementClass::HexaAncf3813x9 if self.compiled_quirks => 0,
            c if c.is_ancf() && !self.compiled_quirks => (0..self.nodes.len())
                .filter_map(|n| self.node_num_coords_pos_level_active(n))
                .sum(),
            _ => self.num_coords_pos_level(),
        }
    }
    /// `GetNodeNumCoordsPosLevel(n)`.
    pub fn node_num_coords_pos_level(&self, n: usize) -> Option<usize> {
        Some(self.node(n)?.coords().1)
    }
    /// `GetNodeNumCoordsPosLevelActive(n)`: the active coordinates of the node of an ANCF element
    /// (`ChNodeFEAbase::GetNumCoordsPosLevelActive`), all coordinates in the other classes.
    pub fn node_num_coords_pos_level_active(&self, n: usize) -> Option<usize> {
        match self.node(n)? {
            NodeRef::Point(p) if self.class.is_ancf() => Some(p.num_coords_pos_level_active()),
            other => Some(other.coords().1),
        }
    }

    /// `IsTetrahedronIntegrationNeeded`: whether loads integrate over the volume coordinates of a tetrahedron, in
    /// 0..1, in place of those of a box, in -1..1.
    pub fn is_tetrahedron_integration_needed(&self) -> bool {
        matches!(
            self.class,
            ElementClass::TetraCorot4 | ElementClass::TetraCorot4P | ElementClass::TetraCorot10
        )
    }
    /// `GetDensity` for the density of the material in kg/m³: zero for `ChElementTetraCorot_4_P`, whose scalar field
    /// takes no gravity load.
    pub fn loadable_density(&self, material_density: f64) -> f64 {
        if self.class == ElementClass::TetraCorot4P {
            0.
        } else {
            material_density
        }
    }

    /// `GetLoadableNumCoordsPosLevel`: the length of the position block.
    pub fn loadable_num_coords_pos_level(&self) -> usize {
        if self.compiled_quirks && self.class == ElementClass::TetraCorot4P {
            return 12;
        }
        self.nodes.iter().map(|n| n.coords().0).sum()
    }
    /// `GetLoadableNumCoordsVelLevel`: the length of the velocity block.
    pub fn loadable_num_coords_vel_level(&self) -> usize {
        if self.compiled_quirks && self.class == ElementClass::TetraCorot4P {
            return 12;
        }
        self.num_coords_pos_level()
    }
    fn state(&self, offset: usize, out: &mut [f64], rate: bool) -> Option<()> {
        let mut block = Vec::new();
        for n in &self.nodes {
            n.append(rate, &mut block)?;
        }
        fits(out, offset, block.len())?;
        out[offset..offset + block.len()].copy_from_slice(&block);
        Some(())
    }
    /// `LoadableGetStateBlockPosLevel`: the positions of the nodes from `offset`.
    pub fn loadable_get_state_block_pos_level(&self, offset: usize, out: &mut [f64]) -> Option<()> {
        self.state(offset, out, false)
    }
    /// `LoadableGetStateBlockVelLevel`: the rates of the nodes from `offset`.
    pub fn loadable_get_state_block_vel_level(&self, offset: usize, out: &mut [f64]) -> Option<()> {
        self.state(offset, out, true)
    }
    /// `LoadableStateIncrement`: `x_new = x + dv` node by node, a quaternion by the exponential of the rotation.
    /// Refused if a new entry overflows.
    pub fn loadable_state_increment(
        &self,
        off_x: usize,
        x_new: &mut [f64],
        x: &[f64],
        off_v: usize,
        dv: &[f64],
    ) -> Option<()> {
        let one_block = self.compiled_quirks && self.class == ElementClass::HexaAncf3813;
        let mut trial = x_new.to_vec();
        let (mut at_x, mut at_v) = (off_x, off_v);
        for n in &self.nodes {
            let start = if one_block {
                off_x.checked_add(3)?
            } else {
                at_x
            };
            match n {
                NodeRef::Point(p) => p.node_int_state_increment(start, &mut trial, x, at_v, dv)?,
                NodeRef::Frame(f) => f.node_int_state_increment(start, &mut trial, x, at_v, dv)?,
            }
            let (pos, vel) = n.coords();
            at_x = at_x.checked_add(pos)?;
            at_v = at_v.checked_add(vel)?;
        }
        let mut entries = trial.iter().zip(x_new.iter());
        entries
            .all(|(new, old)| new.is_finite() || new.to_bits() == old.to_bits())
            .then_some(())?;
        x_new.copy_from_slice(&trial);
        Some(())
    }
    /// `GetNumFieldCoords`: the length of the load vector `F` of `ComputeNF`, the coordinates of the first node.
    pub fn num_field_coords(&self) -> usize {
        self.nodes[0].coords().1
    }
    /// `GetNumSubBlocks`: one per node.
    pub fn num_sub_blocks(&self) -> usize {
        self.nodes.len()
    }
    /// `GetSubBlockOffset(block)`: the offset of the node in the speed vector.
    pub fn sub_block_offset(&self, block: usize) -> Option<u32> {
        Some(self.node(block)?.offset())
    }
    /// `GetSubBlockSize(block)`: the speed coordinates of the node.
    pub fn sub_block_size(&self, block: usize) -> Option<usize> {
        self.node_num_coords_pos_level(block)
    }
    /// `IsSubBlockActive(block)`: whether the node is free. C++ reads past its node list for the central node of
    /// `ChElementHexaANCF_3813_9` (ChElementHexaANCF_3813_9.h:198); here block 8 answers for that node.
    pub fn is_sub_block_active(&self, block: usize) -> Option<bool> {
        Some(!self.node(block)?.is_fixed())
    }
    /// `LoadableGetVariables`: the solver proxies as pairs of the node and the proxy of that node: one per position
    /// and slope vector, also a fixed one, and one for a curvature, field or frame node.
    pub fn loadable_get_variables(&self) -> Vec<(usize, usize)> {
        self.nodes
            .iter()
            .enumerate()
            .flat_map(|(i, n)| {
                let proxies = match n {
                    NodeRef::Point(p) if !matches!(p.kind(), NodeKind::Curv | NodeKind::XyzP) => {
                        p.num_blocks()
                    }
                    _ => 1,
                };
                (0..proxies).map(move |k| (i, k))
            })
            .collect()
    }
}
