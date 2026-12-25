//! ChLinkFieldFrame of src/chrono/fea/multiphysics: a node of a
//! ChFieldDisplacement3D joined to a body frame by three bilateral
//! constraints, the components of the node position minus the attachment
//! point along the axes of the attachment frame.
//!
//! The link stores the node index, the index of the body in the list of its
//! owner and the attachment in body coordinates; the field and the body pose are arguments of each call, as the link
//! reads them through pointers in the class. Positions in m, multipliers
//! and reactions in N. The node takes velocity coordinates `off_node` to
//! `off_node + 2` of a residual, the body `off_body` to `off_body + 5`
//! (translation, then rotation in body axes).
//!
//! The rotational block of the body Jacobian is Aroᵀ ã with a = Aowᵀ (x_node
//! − x_body): the exact derivative of the violation for a rotation in body
//! axes at every pose, also where the constraint does not hold.
use super::node_field::{self, FieldKind, NodeField};
use crate::math::{Coordsys, Frame, Quat, Vec3};
use crate::mbd_matrix::{Matrix, Matrix33};

/// The three rows of one block of the constraint Jacobian.
pub type JacobianBlock = [[f64; 3]; 3];

/// ChLinkFieldFrame.
#[derive(Clone, Debug, PartialEq)]
pub struct FieldFrameLink {
    node: usize,
    body: usize,
    time: f64,
    attach: Coordsys,
    react: Vec3,
    multipliers: [f64; 3],
    rhs: [f64; 3],
    jacobians: Option<(JacobianBlock, JacobianBlock, JacobianBlock)>,
}

fn matrix(q: Quat) -> Result<Matrix33, node_field::Error> {
    Matrix33::from_quaternion(q).ok_or(node_field::Error::InvalidInput)
}

fn rows(m: Matrix33) -> JacobianBlock {
    m.0
}

// ChFrame::TransformPointLocalToParent with the rotation matrix of the body.
fn to_parent(body: Frame, local: Vec3) -> Result<Vec3, node_field::Error> {
    Ok(body.position + matrix(body.rotation)? * local)
}

impl FieldFrameLink {
    /// GetNumAffectedCoords: three of the node and seven of the body.
    pub const NUM_AFFECTED_COORDS: usize = 3 + 7;
    /// GetNumConstraintsBilateral.
    pub const NUM_CONSTRAINTS_BILATERAL: usize = 3;

    /// Values of [Self::archive_out].
    pub const ARCHIVE_SIZE: usize = 10;

    /// Initialize: node `node` of the displacement field `field` joined to
    /// `body` at `pos` in absolute coordinates, or at the node position.
    /// Refused for a node the field does not hold, another field kind or a
    /// nonfinite pose.
    pub fn new(
        field: &NodeField,
        node: usize,
        body: Frame,
        pos: Option<Vec3>,
    ) -> Result<Self, node_field::Error> {
        if field.kind() != FieldKind::Displacement3D {
            return Err(node_field::Error::WrongKind);
        }
        let data = field
            .node_data(node)
            .ok_or(node_field::Error::UnknownNode)?;
        let at = pos.unwrap_or(data.pos().ok_or(node_field::Error::WrongKind)?);
        if !at.is_finite() || !body.position.is_finite() || !body.rotation.is_finite() {
            return Err(node_field::Error::InvalidInput);
        }
        let mut link = Self {
            node,
            body: 0,
            time: 0.,
            attach: Coordsys::new(Vec3::ZERO, Quat::default()),
            react: Vec3::ZERO,
            multipliers: [0.; 3],
            rhs: [0.; 3],
            jacobians: None,
        };
        link.set_attach_position_in_absolute_coords(body, at)?;
        Ok(link)
    }

    /// GetConstrainedNode: the node index in the field.
    pub fn node(&self) -> usize {
        self.node
    }

    /// The same link on body `body` of the owner (0 by default).
    pub fn with_body(mut self, body: usize) -> Self {
        self.body = body;
        self
    }

    /// GetConstrainedBodyFrame: the index of the body whose pose each call
    /// takes.
    pub fn constrained_body(&self) -> usize {
        self.body
    }

    /// Update: stores the time; the class updates nothing else.
    pub fn update(&mut self, time: f64) -> Result<(), node_field::Error> {
        if !time.is_finite() {
            return Err(node_field::Error::InvalidInput);
        }
        self.time = time;
        Ok(())
    }

    /// GetChTime.
    pub fn time(&self) -> f64 {
        self.time
    }

    /// ArchiveOut: the attachment position and rotation w, x, y, z in body
    /// coordinates and the reaction on the node. The compiled method writes
    /// nothing (an empty body); the node and the body are references that
    /// the owner stores.
    pub fn archive_out(&self) -> [f64; Self::ARCHIVE_SIZE] {
        let (p, q, r) = (self.attach.position, self.attach.rotation, self.react);
        [p.x, p.y, p.z, q.w, q.x, q.y, q.z, r.x, r.y, r.z]
    }

    /// ArchiveIn: restores what [Self::archive_out] wrote; refuses a list
    /// of another length, a nonfinite value or a rotation more than 1e-6
    /// from unit length, leaving the link unchanged.
    pub fn archive_in(&mut self, data: &[f64]) -> Result<(), node_field::Error> {
        let &[x, y, z, qw, qx, qy, qz, fx, fy, fz] = data else {
            return Err(node_field::Error::InvalidInput);
        };
        let rotation = Quat::new(qw, qx, qy, qz);
        let unit = (rotation.norm() - 1.).abs() <= 1e-6;
        if !unit || !data.iter().all(|v| v.is_finite()) {
            return Err(node_field::Error::InvalidInput);
        }
        self.attach = Coordsys::new(Vec3::new(x, y, z), rotation);
        self.react = Vec3::new(fx, fy, fz);
        Ok(())
    }

    /// GetAttachPosition, in body coordinates.
    pub fn attach_position(&self) -> Vec3 {
        self.attach.position
    }

    /// GetAttachReference, in body coordinates.
    pub fn attach_reference(&self) -> Coordsys {
        self.attach
    }

    /// SetAttachPositionInBodyCoords.
    pub fn set_attach_position_in_body_coords(
        &mut self,
        pos: Vec3,
    ) -> Result<(), node_field::Error> {
        if !pos.is_finite() {
            return Err(node_field::Error::InvalidInput);
        }
        self.attach.position = pos;
        Ok(())
    }

    /// SetAttachPositionInAbsoluteCoords: ChFrame::TransformPointParentToLocal
    /// of the body.
    pub fn set_attach_position_in_absolute_coords(
        &mut self,
        body: Frame,
        pos: Vec3,
    ) -> Result<(), node_field::Error> {
        let local = matrix(body.rotation)?.transpose() * (pos - body.position);
        self.set_attach_position_in_body_coords(local)
    }

    /// SetAttachReferenceInBodyCoords.
    pub fn set_attach_reference_in_body_coords(
        &mut self,
        csys: Coordsys,
    ) -> Result<(), node_field::Error> {
        if !csys.position.is_finite() || !csys.rotation.is_finite() {
            return Err(node_field::Error::InvalidInput);
        }
        self.attach = csys;
        Ok(())
    }

    /// SetAttachReferenceInAbsoluteCoords: ChCoordsys::TransformParentToLocal
    /// of the body pose.
    pub fn set_attach_reference_in_absolute_coords(
        &mut self,
        body: Frame,
        csys: Coordsys,
    ) -> Result<(), node_field::Error> {
        let local = Coordsys::new(body.position, body.rotation).inverse_transform_coordsys(csys);
        self.set_attach_reference_in_body_coords(local)
    }

    /// GetFrameNodeAbs and GetFrame1Abs: the attachment frame in absolute
    /// coordinates.
    pub fn frame_node_abs(&self, body: Frame) -> Result<Frame, node_field::Error> {
        Ok(Frame::new(
            to_parent(body, self.attach.position)?,
            body.rotation * self.attach.rotation,
        ))
    }

    /// GetFrame2Abs: the identity frame, as the class returns.
    pub fn frame2_abs(&self) -> Frame {
        Frame::new(Vec3::ZERO, Quat::default())
    }

    fn violation_vec(&self, field: &NodeField, body: Frame) -> Result<Vec3, node_field::Error> {
        let pos = field
            .node_data(self.node)
            .and_then(|d| d.pos())
            .ok_or(node_field::Error::UnknownNode)?;
        let arw = matrix(body.rotation * self.attach.rotation)?;
        Ok(arw.transpose() * (pos - to_parent(body, self.attach.position)?))
    }

    /// GetConstraintViolation: the node position minus the attachment point,
    /// in the axes of the attachment frame.
    pub fn constraint_violation(
        &self,
        field: &NodeField,
        body: Frame,
    ) -> Result<[f64; 3], node_field::Error> {
        let c = self.violation_vec(field, body)?;
        Ok([c.x, c.y, c.z])
    }

    /// LoadConstraintJacobians: the blocks on the node translation, the body
    /// translation and the body rotation, stored for
    /// [load_residual_cql](Self::load_residual_cql) and returned.
    pub fn load_constraint_jacobians(
        &mut self,
        field: &NodeField,
        body: Frame,
    ) -> Result<(JacobianBlock, JacobianBlock, JacobianBlock), node_field::Error> {
        let pos = field
            .node_data(self.node)
            .and_then(|d| d.pos())
            .ok_or(node_field::Error::UnknownNode)?;
        let aro = matrix(self.attach.rotation)?;
        let aow = matrix(body.rotation)?;
        let arw = aow * aro;
        let jxn = arw.transpose();
        let jxb = Matrix(jxn.0.map(|r| r.map(|v| -v)));
        let a = aow.transpose() * (pos - body.position);
        let atilde = Matrix([[0., -a.z, a.y], [a.z, 0., -a.x], [-a.y, a.x, 0.]]);
        let jrb = aro.transpose() * atilde;
        let blocks = (rows(jxn), rows(jxb), rows(jrb));
        self.jacobians = Some(blocks);
        Ok(blocks)
    }

    /// IntLoadResidual_CqL: R += c Cqᵀ L with the multipliers at `off_l`,
    /// using the Jacobians of the last
    /// [load_constraint_jacobians](Self::load_constraint_jacobians) (zero
    /// before it, as the class). Refused, with R unchanged, out of range and
    /// for a result that is not finite. The node and the body must not
    /// overlap in R.
    pub fn load_residual_cql(
        &self,
        off_node: usize,
        off_body: usize,
        off_l: usize,
        r: &mut [f64],
        l: &[f64],
        c: f64,
    ) -> Result<(), node_field::Error> {
        let fits = |off: usize, n: usize, len: usize| off.checked_add(n).is_some_and(|e| e <= len);
        if !fits(off_node, 3, r.len()) || !fits(off_body, 6, r.len()) || !fits(off_l, 3, l.len()) {
            return Err(node_field::Error::OutOfRange);
        }
        let Some((jxn, jxb, jrb)) = self.jacobians else {
            return Ok(());
        };
        let mut node = [0.; 3];
        let mut on_body = [0.; 6];
        node.copy_from_slice(&r[off_node..off_node + 3]);
        on_body.copy_from_slice(&r[off_body..off_body + 6]);
        for k in 0..3 {
            let s = l[off_l + k] * c;
            for i in 0..3 {
                node[i] += jxn[k][i] * s;
                on_body[i] += jxb[k][i] * s;
                on_body[3 + i] += jrb[k][i] * s;
            }
        }
        if !node.iter().chain(&on_body).all(|v| v.is_finite()) {
            return Err(node_field::Error::InvalidInput);
        }
        r[off_node..off_node + 3].copy_from_slice(&node);
        r[off_body..off_body + 6].copy_from_slice(&on_body);
        Ok(())
    }

    /// IntLoadConstraint_C: Qc += c C at `off`, each component clamped to
    /// ±`recovery_clamp` when `do_clamp`.
    #[allow(clippy::too_many_arguments)]
    pub fn load_constraint_c(
        &self,
        field: &NodeField,
        body: Frame,
        off: usize,
        qc: &mut [f64],
        c: f64,
        do_clamp: bool,
        recovery_clamp: f64,
    ) -> Result<(), node_field::Error> {
        if off.checked_add(3).is_none_or(|e| e > qc.len()) {
            return Err(node_field::Error::OutOfRange);
        }
        if do_clamp && (recovery_clamp.is_nan() || recovery_clamp < 0.) {
            return Err(node_field::Error::InvalidInput);
        }
        let mut cres = self.violation_vec(field, body)? * c;
        if do_clamp {
            for v in [&mut cres.x, &mut cres.y, &mut cres.z] {
                *v = v.max(-recovery_clamp).min(recovery_clamp);
            }
        }
        let sum = Vec3::new(qc[off], qc[off + 1], qc[off + 2]) + cres;
        if !sum.is_finite() {
            return Err(node_field::Error::InvalidInput);
        }
        qc[off..off + 3].copy_from_slice(&[sum.x, sum.y, sum.z]);
        Ok(())
    }

    /// GetReactionOnNode, in N.
    pub fn reaction_on_node(&self) -> Vec3 {
        self.react
    }

    /// GetReactionOnBody: the opposite of the reaction on the node.
    pub fn reaction_on_body(&self) -> Vec3 {
        -self.react
    }

    /// IntStateGatherReactions.
    pub fn state_gather_reactions(
        &self,
        off: usize,
        l: &mut [f64],
    ) -> Result<(), node_field::Error> {
        let dst = l
            .get_mut(off..off.checked_add(3).ok_or(node_field::Error::OutOfRange)?)
            .ok_or(node_field::Error::OutOfRange)?;
        dst.copy_from_slice(&[self.react.x, self.react.y, self.react.z]);
        Ok(())
    }

    /// IntStateScatterReactions.
    pub fn state_scatter_reactions(
        &mut self,
        off: usize,
        l: &[f64],
    ) -> Result<(), node_field::Error> {
        let src = l
            .get(off..off.checked_add(3).ok_or(node_field::Error::OutOfRange)?)
            .ok_or(node_field::Error::OutOfRange)?;
        self.set_react(Vec3::new(src[0], src[1], src[2]))
    }

    /// IntToDescriptor: the multipliers from L and the right-hand sides from
    /// Qc, both at `off`.
    pub fn to_descriptor(
        &mut self,
        off: usize,
        l: &[f64],
        qc: &[f64],
    ) -> Result<(), node_field::Error> {
        let end = off.checked_add(3).ok_or(node_field::Error::OutOfRange)?;
        let (Some(l), Some(q)) = (l.get(off..end), qc.get(off..end)) else {
            return Err(node_field::Error::OutOfRange);
        };
        if !l.iter().chain(q).all(|v| v.is_finite()) {
            return Err(node_field::Error::InvalidInput);
        }
        self.multipliers.copy_from_slice(l);
        self.rhs.copy_from_slice(q);
        Ok(())
    }

    /// IntFromDescriptor: the multipliers into L at `off`.
    pub fn from_descriptor(&self, off: usize, l: &mut [f64]) -> Result<(), node_field::Error> {
        let dst = l
            .get_mut(off..off.checked_add(3).ok_or(node_field::Error::OutOfRange)?)
            .ok_or(node_field::Error::OutOfRange)?;
        dst.copy_from_slice(&self.multipliers);
        Ok(())
    }

    /// The right-hand sides of the three constraints.
    pub fn right_hand_sides(&self) -> [f64; 3] {
        self.rhs
    }

    /// ConstraintsBiReset: zero right-hand sides.
    pub fn bi_reset(&mut self) {
        self.rhs = [0.; 3];
    }

    /// ConstraintsBiLoad_C: right-hand sides += factor C.
    pub fn bi_load_c(
        &mut self,
        field: &NodeField,
        body: Frame,
        factor: f64,
    ) -> Result<(), node_field::Error> {
        let c = self.violation_vec(field, body)?;
        let mut rhs = self.rhs;
        for (b, v) in rhs.iter_mut().zip([c.x, c.y, c.z]) {
            *b += factor * v;
        }
        if !rhs.iter().all(|v| v.is_finite()) {
            return Err(node_field::Error::InvalidInput);
        }
        self.rhs = rhs;
        Ok(())
    }

    /// ConstraintsBiLoad_Ct: nothing, as the attachment does not move by
    /// itself.
    pub fn bi_load_ct(&mut self, _factor: f64) {}

    /// ConstraintsFetch_react: the reaction from the multipliers times
    /// `factor`.
    pub fn fetch_react(&mut self, factor: f64) -> Result<(), node_field::Error> {
        let [a, b, c] = self.multipliers.map(|m| m * factor);
        self.set_react(Vec3::new(a, b, c))
    }

    fn set_react(&mut self, react: Vec3) -> Result<(), node_field::Error> {
        if !react.is_finite() {
            return Err(node_field::Error::InvalidInput);
        }
        self.react = react;
        Ok(())
    }
}
