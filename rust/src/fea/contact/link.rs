//! Link values of the FEA node constraints: `ChLinkNodeFrame`,
//! `ChLinkNodeFrameGeneric`, `ChLinkNodeSlopeFrame`, `ChLinkNodeNode` and
//! `ChLinkNodeFace`.
//!
//! A link holds the indices of what it joins and its own data (attachment
//! coordinate system, direction, area coordinates, offset, reaction). Its
//! queries read the current positions from a [`LinkState`]: node positions
//! (m), slopes of the xyzD nodes and body coordinate systems. The reaction
//! is the multiplier vector that `IntStateScatterReactions` stores (N, or
//! N m for the torque of a slope link). The constraint rows that the solvers
//! assemble live in `crate::truss` and `crate::ancf_core`; these values give
//! the link queries of the C++ classes.
//!
//! A C++ link queried before `Initialize` dereferences a null node; here such
//! a query returns [`LinkError::Uninitialized`]. Every setter checks its input
//! and leaves the link unchanged when it rejects it.
//!
//! One C++ defect is behind the `compiled_quirks` flag of [`NodeFaceLink`]:
//! `ChLinkNodeFace::GetReactionOnTriangle` returns `-m_react`, the sign of the
//! reaction on the node, although the triangle takes the opposite force. The
//! documented behaviour returns `+m_react`.

mod iga;
pub use iga::{BeamIgaFrameLink, IgaElement, MAX_IGA_ELEMENTS, MAX_IGA_ORDER};

use super::NodeKind;
use crate::{
    basis::Basis3,
    math::{Coordsys, Quat, Vec3, Wrench},
    mbd_matrix::{star33, Matrix, Matrix33},
    rotation::raw_quat_matrix,
};

/// The positions a link reads: node positions (m), the slope of each node
/// that has one (the D vector of `ChNodeFEAxyzD`, indexed like `nodes`) and
/// the body coordinate systems (unit quaternions).
#[derive(Clone, Copy, Debug, Default)]
pub struct LinkState<'a> {
    pub nodes: &'a [Vec3],
    pub slopes: &'a [Vec3],
    pub bodies: &'a [Coordsys],
}

/// Why a link call was refused.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LinkError {
    /// A node or body index outside the state.
    Index,
    /// A non-finite value, a quaternion that is not unit, a zero direction or
    /// a reaction vector of the wrong length.
    Value,
    /// A query that needs the joined items before `Initialize`.
    Uninitialized,
    /// A call that the C++ class of this link does not have, a second
    /// `Initialize` of a face link, a node kind that the link does not take
    /// or a degenerate triangle.
    Kind,
}

fn mat(q: Quat) -> Matrix33 {
    Matrix(raw_quat_matrix(q))
}

fn finite(v: Vec3) -> Result<Vec3, LinkError> {
    v.is_finite().then_some(v).ok_or(LinkError::Value)
}

fn unit_csys(c: Coordsys) -> Result<Coordsys, LinkError> {
    let q = c.rotation;
    let n2 = q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z;
    (c.position.is_finite() && q.is_finite() && (n2 - 1.).abs() <= 1e-10)
        .then_some(c)
        .ok_or(LinkError::Value)
}

impl LinkState<'_> {
    fn node(&self, i: usize) -> Result<Vec3, LinkError> {
        self.nodes.get(i).copied().ok_or(LinkError::Index)
    }

    fn slope(&self, i: usize) -> Result<Vec3, LinkError> {
        self.slopes.get(i).copied().ok_or(LinkError::Index)
    }

    fn body(&self, i: usize) -> Result<Coordsys, LinkError> {
        self.bodies.get(i).copied().ok_or(LinkError::Index)
    }
}

/// `ChLinkNodeFrame` (all three axes) and `ChLinkNodeFrameGeneric` (the axes
/// chosen by three toggles): a node held at a coordinate system fixed in a
/// body.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct NodeFrameLink {
    generic: bool,
    constrained: [bool; 3],
    node: Option<usize>,
    body: Option<usize>,
    csys: Coordsys,
    react: Vec3,
}

impl Default for NodeFrameLink {
    fn default() -> Self {
        Self::new()
    }
}

impl NodeFrameLink {
    /// `ChLinkNodeFrame()`: the identity attachment and a zero reaction.
    pub fn new() -> Self {
        Self {
            generic: false,
            constrained: [true; 3],
            node: None,
            body: None,
            csys: Coordsys::IDENTITY,
            react: Vec3::ZERO,
        }
    }

    /// `ChLinkNodeFrameGeneric(mc_x, mc_y, mc_z)`; C++ defaults all three to
    /// true.
    pub fn new_generic(constrained: [bool; 3]) -> Self {
        Self {
            generic: true,
            constrained,
            ..Self::new()
        }
    }

    /// True for a `ChLinkNodeFrameGeneric`.
    pub fn is_generic(&self) -> bool {
        self.generic
    }

    /// `GetNumConstraintsBilateral`: 3, or the number of toggles that are on.
    pub fn num_constraints_bilateral(&self) -> usize {
        self.constrained.iter().filter(|&&c| c).count()
    }

    /// `GetNumAffectedCoords`: 3 node and 7 body coordinates.
    pub fn num_affected_coords(&self) -> usize {
        3 + 7
    }

    /// `IsConstrainedX`.
    pub fn is_constrained_x(&self) -> bool {
        self.constrained[0]
    }

    /// `IsConstrainedY`.
    pub fn is_constrained_y(&self) -> bool {
        self.constrained[1]
    }

    /// `IsConstrainedZ`.
    pub fn is_constrained_z(&self) -> bool {
        self.constrained[2]
    }

    /// `ChLinkNodeFrameGeneric::SetConstrainedCoords`. Refused for a
    /// `ChLinkNodeFrame`, which has no toggles.
    pub fn set_constrained_coords(&mut self, x: bool, y: bool, z: bool) -> Result<(), LinkError> {
        if !self.generic {
            return Err(LinkError::Kind);
        }
        self.constrained = [x, y, z];
        Ok(())
    }

    /// `Initialize(node, body, pos)`: the attachment point is `pos` (absolute,
    /// m), or the current node position for `None`. `ChLinkNodeFrame` keeps
    /// its attachment rotation; `ChLinkNodeFrameGeneric` calls
    /// `Initialize(node, body, ChCoordsys(pos))`, which aligns the attachment
    /// with the absolute axes.
    pub fn initialize(
        &mut self,
        state: &LinkState,
        node: usize,
        body: usize,
        pos: Option<Vec3>,
    ) -> Result<(), LinkError> {
        let p = finite(pos.map_or_else(|| state.node(node), Ok)?)?;
        if self.generic {
            return self.initialize_csys(state, node, body, Coordsys::new(p, Quat::IDENTITY));
        }
        let b = unit_csys(state.body(body)?)?;
        state.node(node)?;
        self.node = Some(node);
        self.body = Some(body);
        self.csys.position = b.inverse_transform_point(p);
        Ok(())
    }

    /// `ChLinkNodeFrameGeneric::Initialize(node, body, csys_abs)`: the
    /// attachment is `csys_abs` in body coordinates. Refused for a
    /// `ChLinkNodeFrame`.
    pub fn initialize_csys(
        &mut self,
        state: &LinkState,
        node: usize,
        body: usize,
        csys_abs: Coordsys,
    ) -> Result<(), LinkError> {
        if !self.generic {
            return Err(LinkError::Kind);
        }
        let b = unit_csys(state.body(body)?)?;
        state.node(node)?;
        let c = unit_csys(csys_abs)?;
        self.node = Some(node);
        self.body = Some(body);
        self.csys = b.inverse_transform_coordsys(c);
        Ok(())
    }

    /// `GetConstrainedNode`.
    pub fn constrained_node(&self) -> Option<usize> {
        self.node
    }

    /// `GetConstrainedBodyFrame`.
    pub fn constrained_body_frame(&self) -> Option<usize> {
        self.body
    }

    /// `GetAttachPosition`, in body coordinates (m).
    pub fn attach_position(&self) -> Vec3 {
        self.csys.position
    }

    /// `GetAttachReference`, in body coordinates.
    pub fn attach_reference(&self) -> Coordsys {
        self.csys
    }

    /// `SetAttachPositionInBodyCoords`.
    pub fn set_attach_position_in_body_coords(&mut self, pos: Vec3) -> Result<(), LinkError> {
        self.csys.position = finite(pos)?;
        Ok(())
    }

    fn body_csys(&self, state: &LinkState) -> Result<Coordsys, LinkError> {
        unit_csys(state.body(self.body.ok_or(LinkError::Uninitialized)?)?)
    }

    /// `SetAttachPositionInAbsoluteCoords`.
    pub fn set_attach_position_in_absolute_coords(
        &mut self,
        state: &LinkState,
        pos: Vec3,
    ) -> Result<(), LinkError> {
        let b = self.body_csys(state)?;
        self.csys.position = b.inverse_transform_point(finite(pos)?);
        Ok(())
    }

    /// `SetAttachReferenceInBodyCoords`.
    pub fn set_attach_reference_in_body_coords(&mut self, csys: Coordsys) -> Result<(), LinkError> {
        self.csys = unit_csys(csys)?;
        Ok(())
    }

    /// `SetAttachReferenceInAbsoluteCoords`.
    pub fn set_attach_reference_in_absolute_coords(
        &mut self,
        state: &LinkState,
        csys: Coordsys,
    ) -> Result<(), LinkError> {
        let b = self.body_csys(state)?;
        self.csys = b.inverse_transform_coordsys(unit_csys(csys)?);
        Ok(())
    }

    /// `GetConstraintViolation`: the node offset from the attachment point in
    /// attachment axes (m). Three entries whatever the toggles, as in C++.
    pub fn constraint_violation(&self, state: &LinkState) -> Result<Vec<f64>, LinkError> {
        let b = self.body_csys(state)?;
        let p = state.node(self.node.ok_or(LinkError::Uninitialized)?)?;
        let arw = mat(b.rotation * self.csys.rotation);
        let r = arw.transpose() * (p - b.transform_point(self.csys.position));
        Ok(vec![r.x, r.y, r.z])
    }

    /// `GetFrameNodeAbs`: `m_csys >> body`, the attachment in absolute
    /// coordinates.
    pub fn frame_node_abs(&self, state: &LinkState) -> Result<Coordsys, LinkError> {
        let b = self.body_csys(state)?;
        Ok(Coordsys::new(
            b.transform_point(self.csys.position),
            b.rotation * self.csys.rotation,
        ))
    }

    /// `IntStateScatterReactions`: one multiplier per constrained axis, in
    /// X, Y, Z order; the reaction of an axis that is off keeps its value.
    pub fn state_scatter_reactions(&mut self, l: &[f64]) -> Result<(), LinkError> {
        if l.len() != self.num_constraints_bilateral() || l.iter().any(|x| !x.is_finite()) {
            return Err(LinkError::Value);
        }
        let mut values = l.iter();
        let mut r = [self.react.x, self.react.y, self.react.z];
        for (slot, _) in r.iter_mut().zip(self.constrained).filter(|(_, c)| *c) {
            *slot = *values.next().ok_or(LinkError::Value)?;
        }
        self.react = Vec3::new(r[0], r[1], r[2]);
        Ok(())
    }

    /// `IntStateGatherReactions`.
    pub fn state_gather_reactions(&self) -> Vec<f64> {
        [self.react.x, self.react.y, self.react.z]
            .into_iter()
            .zip(self.constrained)
            .filter_map(|(r, c)| c.then_some(r))
            .collect()
    }

    /// `GetReactionOnNode`, in attachment axes (N).
    pub fn reaction_on_node(&self) -> Vec3 {
        self.react
    }

    /// `GetReactionOnBody`, in attachment axes (N).
    pub fn reaction_on_body(&self) -> Vec3 {
        -self.react
    }

    /// `GetReaction1`: the force on the node, no torque.
    pub fn reaction1(&self) -> Wrench {
        Wrench {
            force: self.reaction_on_node(),
            torque: Vec3::ZERO,
        }
    }

    /// `GetReaction2`: the force on the body, no torque.
    pub fn reaction2(&self) -> Wrench {
        Wrench {
            force: self.reaction_on_body(),
            torque: Vec3::ZERO,
        }
    }
}

/// `ChLinkNodeSlopeFrame`: the slope of an xyzD node held along a direction
/// fixed in a body (two constraints, on the Y and Z attachment axes).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct NodeSlopeFrameLink {
    node: Option<usize>,
    body: Option<usize>,
    csys: Coordsys,
    react: Vec3,
}

impl Default for NodeSlopeFrameLink {
    fn default() -> Self {
        Self::new()
    }
}

impl NodeSlopeFrameLink {
    /// `ChLinkNodeSlopeFrame()`: the identity attachment, a zero reaction.
    pub fn new() -> Self {
        Self {
            node: None,
            body: None,
            csys: Coordsys::IDENTITY,
            react: Vec3::ZERO,
        }
    }

    /// `GetNumConstraintsBilateral`: 2.
    pub fn num_constraints_bilateral(&self) -> usize {
        2
    }

    /// `GetNumAffectedCoords`: 3 slope and 4 body rotation coordinates.
    pub fn num_affected_coords(&self) -> usize {
        3 + 4
    }

    /// `Initialize(node, body, dir)`: the direction is `dir` (absolute), or
    /// the current slope of the node for `None`.
    pub fn initialize(
        &mut self,
        state: &LinkState,
        node: usize,
        body: usize,
        dir: Option<Vec3>,
    ) -> Result<(), LinkError> {
        let d = finite(dir.map_or_else(|| state.slope(node), Ok)?)?;
        state.node(node)?;
        state.slope(node)?;
        let b = unit_csys(state.body(body)?)?;
        let rot = Self::axis_rotation(b.inverse_transform_direction(d))?;
        self.node = Some(node);
        self.body = Some(body);
        self.csys = Coordsys::new(Vec3::ZERO, rot);
        Ok(())
    }

    /// `ChMatrix33::SetFromAxisX` with the default +Y suggestion, as a
    /// quaternion.
    fn axis_rotation(dir: Vec3) -> Result<Quat, LinkError> {
        Basis3::from_axis_x(finite(dir)?, None)
            .map(|b| b.quaternion())
            .ok_or(LinkError::Value)
    }

    /// `GetConstrainedNode`.
    pub fn constrained_node(&self) -> Option<usize> {
        self.node
    }

    /// `GetConstrainedBodyFrame`.
    pub fn constrained_body_frame(&self) -> Option<usize> {
        self.body
    }

    /// `GetDirection`: `GetAxisX` of the attachment rotation, in body
    /// coordinates.
    pub fn direction(&self) -> Vec3 {
        let Quat { w, x, y, z } = self.csys.rotation;
        Vec3::new(
            (w * w + x * x) * 2. - 1.,
            (x * y + w * z) * 2.,
            (x * z - w * y) * 2.,
        )
    }

    /// The attachment coordinate system, in body coordinates.
    pub fn attach_reference(&self) -> Coordsys {
        self.csys
    }

    /// `SetDirectionInBodyCoords`: also resets the attachment position.
    pub fn set_direction_in_body_coords(&mut self, dir: Vec3) -> Result<(), LinkError> {
        self.csys = Coordsys::new(Vec3::ZERO, Self::axis_rotation(dir)?);
        Ok(())
    }

    fn body_csys(&self, state: &LinkState) -> Result<Coordsys, LinkError> {
        unit_csys(state.body(self.body.ok_or(LinkError::Uninitialized)?)?)
    }

    /// `SetDirectionInAbsoluteCoords`.
    pub fn set_direction_in_absolute_coords(
        &mut self,
        state: &LinkState,
        dir: Vec3,
    ) -> Result<(), LinkError> {
        let b = self.body_csys(state)?;
        self.set_direction_in_body_coords(b.inverse_transform_direction(finite(dir)?))
    }

    fn slope(&self, state: &LinkState) -> Result<Vec3, LinkError> {
        state.slope(self.node.ok_or(LinkError::Uninitialized)?)
    }

    /// `GetConstraintViolation`: the Y and Z components of the slope in
    /// attachment axes.
    pub fn constraint_violation(&self, state: &LinkState) -> Result<Vec<f64>, LinkError> {
        let b = self.body_csys(state)?;
        let r = mat(b.rotation * self.csys.rotation).transpose() * self.slope(state)?;
        Ok(vec![r.y, r.z])
    }

    /// `GetFrameNodeAbs`: the node position with the absolute attachment
    /// rotation.
    pub fn frame_node_abs(&self, state: &LinkState) -> Result<Coordsys, LinkError> {
        let b = self.body_csys(state)?;
        let p = state.node(self.node.ok_or(LinkError::Uninitialized)?)?;
        Ok(Coordsys::new(p, b.rotation * self.csys.rotation))
    }

    /// `IntStateScatterReactions`: the Y and Z multipliers (the X reaction
    /// is never written).
    pub fn state_scatter_reactions(&mut self, l: &[f64]) -> Result<(), LinkError> {
        let &[y, z] = l else {
            return Err(LinkError::Value);
        };
        if !(y.is_finite() && z.is_finite()) {
            return Err(LinkError::Value);
        }
        self.react = Vec3::new(self.react.x, y, z);
        Ok(())
    }

    /// `IntStateGatherReactions`.
    pub fn state_gather_reactions(&self) -> Vec<f64> {
        vec![self.react.y, self.react.z]
    }

    /// `GetReactionOnBody`: the torque (N m) `C^T (C^T [z]~)^T react`, with
    /// `z` the slope in body axes and `C` the attachment rotation.
    pub fn reaction_on_body(&self, state: &LinkState) -> Result<Vec3, LinkError> {
        let b = self.body_csys(state)?;
        let c = mat(self.csys.rotation);
        let z = mat(b.rotation).transpose() * self.slope(state)?;
        let phi_q = c.transpose() * star33(z);
        Ok(c.transpose() * (phi_q.transpose() * self.react))
    }

    /// `GetReactionOnNode`: minus the torque on the body.
    pub fn reaction_on_node(&self, state: &LinkState) -> Result<Vec3, LinkError> {
        Ok(-self.reaction_on_body(state)?)
    }

    /// `GetReaction1`: the torque on the node, no force.
    pub fn reaction1(&self, state: &LinkState) -> Result<Wrench, LinkError> {
        Ok(Wrench {
            force: Vec3::ZERO,
            torque: self.reaction_on_node(state)?,
        })
    }

    /// `GetReaction2`: the torque on the body, no force.
    pub fn reaction2(&self, state: &LinkState) -> Result<Wrench, LinkError> {
        Ok(Wrench {
            force: Vec3::ZERO,
            torque: self.reaction_on_body(state)?,
        })
    }
}

/// `ChLinkNodeNode`: two xyz nodes held at the same position.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct NodeNodeLink {
    nodes: Option<[usize; 2]>,
    react: Vec3,
}

impl NodeNodeLink {
    /// `ChLinkNodeNode()`: no nodes, a zero reaction.
    pub fn new() -> Self {
        Self::default()
    }

    /// `GetNumConstraintsBilateral`: 3.
    pub fn num_constraints_bilateral(&self) -> usize {
        3
    }

    /// `GetNumAffectedCoords`: 3 + 3.
    pub fn num_affected_coords(&self) -> usize {
        3 + 3
    }

    /// `Initialize(node1, node2)`.
    pub fn initialize(
        &mut self,
        state: &LinkState,
        node1: usize,
        node2: usize,
    ) -> Result<(), LinkError> {
        state.node(node1)?;
        state.node(node2)?;
        self.nodes = Some([node1, node2]);
        Ok(())
    }

    /// `GetNode1`.
    pub fn node1(&self) -> Option<usize> {
        self.nodes.map(|n| n[0])
    }

    /// `GetNode2`.
    pub fn node2(&self) -> Option<usize> {
        self.nodes.map(|n| n[1])
    }

    fn positions(&self, state: &LinkState) -> Result<[Vec3; 2], LinkError> {
        let [a, b] = self.nodes.ok_or(LinkError::Uninitialized)?;
        Ok([state.node(a)?, state.node(b)?])
    }

    /// `GetConstraintViolation`: position of node 1 minus node 2 (m).
    pub fn constraint_violation(&self, state: &LinkState) -> Result<Vec<f64>, LinkError> {
        let [a, b] = self.positions(state)?;
        let r = a - b;
        Ok(vec![r.x, r.y, r.z])
    }

    /// `GetFrameNode1Abs`: node 1 with the absolute axes.
    pub fn frame_node1_abs(&self, state: &LinkState) -> Result<Coordsys, LinkError> {
        Ok(Coordsys::new(self.positions(state)?[0], Quat::IDENTITY))
    }

    /// `GetFrameNode2Abs`: node 2 with the absolute axes.
    pub fn frame_node2_abs(&self, state: &LinkState) -> Result<Coordsys, LinkError> {
        Ok(Coordsys::new(self.positions(state)?[1], Quat::IDENTITY))
    }

    /// `IntStateScatterReactions`: three multipliers.
    pub fn state_scatter_reactions(&mut self, l: &[f64]) -> Result<(), LinkError> {
        self.react = scatter3(l)?;
        Ok(())
    }

    /// `IntStateGatherReactions`.
    pub fn state_gather_reactions(&self) -> Vec<f64> {
        vec![self.react.x, self.react.y, self.react.z]
    }

    /// `GetReactionOnNode1`, absolute (N).
    pub fn reaction_on_node1(&self) -> Vec3 {
        self.react
    }

    /// `GetReactionOnNode2`, absolute (N).
    pub fn reaction_on_node2(&self) -> Vec3 {
        -self.react
    }

    /// `GetReaction1`: the force on node 1, no torque.
    pub fn reaction1(&self) -> Wrench {
        Wrench {
            force: self.reaction_on_node1(),
            torque: Vec3::ZERO,
        }
    }

    /// `GetReaction2`: the force on node 2, no torque.
    pub fn reaction2(&self) -> Wrench {
        Wrench {
            force: self.reaction_on_node2(),
            torque: Vec3::ZERO,
        }
    }
}

fn scatter3(l: &[f64]) -> Result<Vec3, LinkError> {
    match *l {
        [x, y, z] if l.iter().all(|v| v.is_finite()) => Ok(Vec3::new(x, y, z)),
        _ => Err(LinkError::Value),
    }
}

/// `ChLinkNodeFace`: a node (xyz or xyzrot) held at a point of a triangle of
/// three nodes of one kind, at an offset along the triangle normal.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct NodeFaceLink {
    point: Option<(usize, NodeKind)>,
    triangle: Option<([usize; 3], NodeKind)>,
    area: [f64; 2],
    offset: f64,
    react: Vec3,
    compiled_quirks: bool,
}

impl NodeFaceLink {
    /// `ChLinkNodeFace()`: zero area coordinates and offset.
    pub fn new() -> Self {
        Self::default()
    }

    /// With `true`, [`Self::reaction_on_triangle`] gives the compiled sign.
    pub fn set_compiled_quirks(&mut self, on: bool) {
        self.compiled_quirks = on;
    }

    /// The `compiled_quirks` flag.
    pub fn compiled_quirks(&self) -> bool {
        self.compiled_quirks
    }

    /// `GetNumConstraintsBilateral`: 3.
    pub fn num_constraints_bilateral(&self) -> usize {
        3
    }

    /// `GetNumAffectedCoords`: 3 or 6 for the node plus 9 or 18 for the
    /// triangle; `None` before `Initialize`.
    pub fn num_affected_coords(&self) -> Option<usize> {
        let (_, p) = self.point?;
        let (_, t) = self.triangle?;
        Some(p.vel_coords() + 3 * t.vel_coords())
    }

    /// The four `Initialize(nodeA, nodeB1, nodeB2, nodeB3)` overloads, by
    /// the kinds of the node and of the triangle (xyz or xyzrot). The area
    /// coordinates and the offset come from `PointTrianglePlaneDistance` of
    /// the current positions. A second call, a field node or a degenerate
    /// triangle is refused.
    pub fn initialize(
        &mut self,
        state: &LinkState,
        point: (usize, NodeKind),
        triangle: ([usize; 3], NodeKind),
    ) -> Result<(), LinkError> {
        if self.point.is_some() || [point.1, triangle.1].contains(&NodeKind::FieldXyz) {
            return Err(LinkError::Kind);
        }
        let p = state.node(point.0)?;
        let [a, b, c] = triangle.0.map(|i| state.node(i));
        let (d, s2, s3) = super::triangle_plane_distance(p, a?, b?, c?).ok_or(LinkError::Kind)?;
        self.point = Some(point);
        self.triangle = Some(triangle);
        self.area = [s2, s3];
        self.offset = d;
        Ok(())
    }

    /// The joined node and its kind.
    pub fn point(&self) -> Option<(usize, NodeKind)> {
        self.point
    }

    /// The triangle nodes and their kind.
    pub fn triangle(&self) -> Option<([usize; 3], NodeKind)> {
        self.triangle
    }

    /// `SetAreaCoords(s2, s3)`, the weights of vertices 2 and 3.
    pub fn set_area_coords(&mut self, s2: f64, s3: f64) -> Result<(), LinkError> {
        if !(s2.is_finite() && s3.is_finite()) {
            return Err(LinkError::Value);
        }
        self.area = [s2, s3];
        Ok(())
    }

    /// `GetAreaCoords`.
    pub fn area_coords(&self) -> (f64, f64) {
        (self.area[0], self.area[1])
    }

    /// `SetOffset`, along the triangle normal (m).
    pub fn set_offset(&mut self, d: f64) -> Result<(), LinkError> {
        if !d.is_finite() {
            return Err(LinkError::Value);
        }
        self.offset = d;
        Ok(())
    }

    /// `GetOffset`.
    pub fn offset(&self) -> f64 {
        self.offset
    }

    /// `GetFrameNodeAbs`: the node position with the absolute axes.
    pub fn frame_node_abs(&self, state: &LinkState) -> Result<Coordsys, LinkError> {
        let (i, _) = self.point.ok_or(LinkError::Uninitialized)?;
        Ok(Coordsys::new(state.node(i)?, Quat::IDENTITY))
    }

    /// `IntStateScatterReactions`: three multipliers.
    pub fn state_scatter_reactions(&mut self, l: &[f64]) -> Result<(), LinkError> {
        self.react = scatter3(l)?;
        Ok(())
    }

    /// `IntStateGatherReactions`.
    pub fn state_gather_reactions(&self) -> Vec<f64> {
        vec![self.react.x, self.react.y, self.react.z]
    }

    /// `GetReactionOnNode`: `-m_react`, absolute (N).
    pub fn reaction_on_node(&self) -> Vec3 {
        -self.react
    }

    /// `GetReactionOnTriangle`: `+m_react`, the opposite of the force on
    /// the node; `-m_react` with `compiled_quirks`, as compiled.
    pub fn reaction_on_triangle(&self) -> Vec3 {
        if self.compiled_quirks {
            -self.react
        } else {
            self.react
        }
    }

    /// `GetReaction1`: the force on the node in the axes of
    /// `GetFrame1Abs`, which are the absolute axes.
    pub fn reaction1(&self, state: &LinkState) -> Result<Wrench, LinkError> {
        Ok(Wrench {
            force: self
                .frame_node_abs(state)?
                .inverse_transform_direction(self.reaction_on_node()),
            torque: Vec3::ZERO,
        })
    }

    /// `GetReaction2`: the force on the triangle in the axes of
    /// `GetFrame2Abs`, which C++ leaves as the identity frame.
    pub fn reaction2(&self) -> Wrench {
        Wrench {
            force: Coordsys::IDENTITY.inverse_transform_direction(self.reaction_on_triangle()),
            torque: Vec3::ZERO,
        }
    }
}
