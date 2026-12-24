//! `ChLinkBeamIGAFrame`: a point of a chain of IGA beam elements
//! (`ChElementBeamIGA`) that slides through an outlet frame fixed in a body.
//! The beam point nearest to the outlet is searched at six samples per
//! element, and two bilateral constraints keep the Y and Z offsets of that
//! point from the outlet, in outlet axes, at zero.
//!
//! One C++ defect is behind `compiled_quirks`: `IntLoadConstraint_C`
//! computes the clamped offset but its `Qc +=` lines are commented out
//! (ChLinkBeamIGAFrame.cpp:174-176), so the time steppers that read the
//! constraint residual through it get none, while `ConstraintsBiLoad_C`
//! loads it. By default [`BeamIgaFrameLink::load_constraint_c`] adds it.

use super::{finite, mat, unit_csys, LinkError, LinkState};
use crate::{
    bspline::Basis,
    math::{Coordsys, Vec3},
    mbd_matrix::star33,
};

/// Largest number of elements one link slides along.
pub const MAX_IGA_ELEMENTS: usize = 50_000;
/// Largest B-spline order of an element.
pub const MAX_IGA_ORDER: usize = 8;
/// Samples per element of the nearest point search, as C++.
const SAMPLES: usize = 6;

/// One `ChElementBeamIGA` as the link sees it: its control nodes (indices
/// into [`LinkState::nodes`]) and its local knot sequence, of length twice
/// the node count. The order is the node count minus one.
#[derive(Clone, Debug, PartialEq)]
pub struct IgaElement {
    nodes: Vec<usize>,
    basis: Basis,
}

impl IgaElement {
    /// `SetNodesGenericOrder(nodes, knots, order)` with `order = nodes - 1`:
    /// refuses an order outside 1..=[`MAX_IGA_ORDER`], a knot sequence of
    /// another length, non-finite, decreasing or with an empty span.
    pub fn new(nodes: Vec<usize>, knots: Vec<f64>) -> Result<Self, LinkError> {
        let n = nodes.len();
        if !(2..=MAX_IGA_ORDER + 1).contains(&n) || knots.len() != 2 * n {
            return Err(LinkError::Value);
        }
        let basis = Basis::new(n - 1, n, Some(knots)).ok_or(LinkError::Value)?;
        Ok(Self { nodes, basis })
    }

    /// `GetNodes`, as node indices.
    pub fn nodes(&self) -> &[usize] {
        &self.nodes
    }

    /// `GetKnotSequence`.
    pub fn knots(&self) -> &[f64] {
        self.basis.knots()
    }

    /// The B-spline order.
    pub fn order(&self) -> usize {
        self.basis.degree()
    }

    /// `GetU1`: the knot where the span of the element starts.
    pub fn u1(&self) -> f64 {
        self.basis.domain()[0]
    }

    /// `GetU2`: the knot where the span ends.
    pub fn u2(&self) -> f64 {
        self.basis.domain()[1]
    }

    /// The basis weight of each node at knot parameter `u`
    /// (`ChBasisToolsBSpline::BasisEvaluate` on the span of the element).
    pub fn weights(&self, u: f64) -> Result<Vec<f64>, LinkError> {
        let (first, mut rows) = self.basis.evaluate(u, 0).ok_or(LinkError::Value)?;
        debug_assert_eq!(first, 0);
        Ok(rows.swap_remove(0))
    }

    /// `EvaluateSectionPoint(eta)`: the beam point (m) at `eta` in -1..1 over
    /// the span, from the current node positions.
    pub fn section_point(&self, eta: f64, state: &LinkState) -> Result<Vec3, LinkError> {
        let [u1, u2] = [self.u1(), self.u2()];
        let u = u1 + ((eta + 1.) / 2.) * (u2 - u1);
        let n = self.weights(u)?;
        let mut point = Vec3::ZERO;
        for (&w, &i) in n.iter().zip(&self.nodes) {
            point += state.node(i)? * w;
        }
        Ok(point)
    }
}

/// `ChLinkBeamIGAFrame`.
#[derive(Clone, Debug, PartialEq)]
pub struct BeamIgaFrameLink {
    elements: Vec<IgaElement>,
    body: Option<usize>,
    csys: Coordsys,
    react: Vec3,
    tau: f64,
    active: usize,
    compiled_quirks: bool,
}

impl Default for BeamIgaFrameLink {
    fn default() -> Self {
        Self::new()
    }
}

impl BeamIgaFrameLink {
    /// `ChLinkBeamIGAFrame()`: no elements or body, the attachment at the body
    /// origin with body axes and a zero reaction.
    pub fn new() -> Self {
        Self {
            elements: Vec::new(),
            body: None,
            csys: Coordsys::IDENTITY,
            react: Vec3::ZERO,
            tau: 0.,
            active: 0,
            compiled_quirks: false,
        }
    }

    /// With `on`, [`Self::load_constraint_c`] adds nothing, as compiled.
    pub fn set_compiled_quirks(&mut self, on: bool) {
        self.compiled_quirks = on;
    }

    /// The `compiled_quirks` flag.
    pub fn compiled_quirks(&self) -> bool {
        self.compiled_quirks
    }

    /// `GetNumAffectedCoords`: three per node of the active element plus the
    /// seven of the body, as the C++ header counts them.
    pub fn num_affected_coords(&self) -> usize {
        self.active_nodes().len() * 3 + 7
    }

    /// `GetNumConstraintsBilateral`: 2.
    pub fn num_constraints_bilateral(&self) -> usize {
        2
    }

    fn active_nodes(&self) -> &[usize] {
        self.elements.get(self.active).map_or(&[], |e| e.nodes())
    }

    fn body_csys(&self, state: &LinkState) -> Result<Coordsys, LinkError> {
        unit_csys(state.body(self.body.ok_or(LinkError::Uninitialized)?)?)
    }

    /// `Initialize(elements, body, pos)`: the elements must share one order.
    /// The nearest point is searched from the outlet before the attachment
    /// moves (from the body origin on a new link, as C++), then the
    /// attachment goes to `pos` (absolute, m), or the body origin for `None`.
    pub fn initialize(
        &mut self,
        state: &LinkState,
        elements: Vec<IgaElement>,
        body: usize,
        pos: Option<Vec3>,
    ) -> Result<(), LinkError> {
        if elements.is_empty() || elements.len() > MAX_IGA_ELEMENTS {
            return Err(LinkError::Value);
        }
        if elements.iter().any(|e| e.order() != elements[0].order()) {
            return Err(LinkError::Value);
        }
        let b = unit_csys(state.body(body)?)?;
        let p = finite(pos.unwrap_or(b.position))?;
        let mut next = Self {
            elements,
            body: Some(body),
            ..self.clone()
        };
        next.update(state)?;
        next.csys.position = b.inverse_transform_point(p);
        *self = next;
        Ok(())
    }

    /// `Update` (`UpdateNodes`): the knot parameter `tau` and the active
    /// element of the beam sample nearest to the outlet; the first of equal
    /// distances wins. Leaves the link unchanged on a missing node or body.
    pub fn update(&mut self, state: &LinkState) -> Result<(), LinkError> {
        let b = self.body_csys(state)?;
        let outlet = b.transform_point(self.csys.position);
        let (mut best, mut tau, mut active) = (1e30, 0., 0);
        for (iel, e) in self.elements.iter().enumerate() {
            let [u1, u2] = [e.u1(), e.u2()];
            for ip in 0..SAMPLES {
                let u = u1 + (u2 - u1) * ip as f64 / (SAMPLES - 1) as f64;
                let eta = (2. * (u - u1) / (u2 - u1)) - 1.;
                let d = (e.section_point(eta, state)? - outlet)
                    .norm_squared()
                    .sqrt();
                if d < best {
                    (best, tau, active) = (d, u, iel);
                }
            }
        }
        (self.tau, self.active) = (tau, active);
        Ok(())
    }

    /// The knot parameter of the nearest sample, from the last update.
    pub fn tau(&self) -> f64 {
        self.tau
    }

    /// The index of the active element, from the last update.
    pub fn active_element(&self) -> usize {
        self.active
    }

    /// `GetConstrainedElements`.
    pub fn constrained_elements(&self) -> &[IgaElement] {
        &self.elements
    }

    /// `GetConstrainedBodyFrame`.
    pub fn constrained_body_frame(&self) -> Option<usize> {
        self.body
    }

    /// `GetAttachPosition`: in body coordinates (m).
    pub fn attach_position(&self) -> Vec3 {
        self.csys.position
    }

    /// `GetAttachReference`: the outlet in body coordinates; X is the outlet
    /// direction.
    pub fn attach_reference(&self) -> Coordsys {
        self.csys
    }

    /// `SetAttachPositionInBodyCoords`.
    pub fn set_attach_position_in_body_coords(&mut self, pos: Vec3) -> Result<(), LinkError> {
        self.csys.position = finite(pos)?;
        Ok(())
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

    /// `GetFrameBodyAbs`: `m_csys >> body`, the outlet in absolute
    /// coordinates.
    pub fn frame_body_abs(&self, state: &LinkState) -> Result<Coordsys, LinkError> {
        let b = self.body_csys(state)?;
        Ok(Coordsys::new(
            b.transform_point(self.csys.position),
            b.rotation * self.csys.rotation,
        ))
    }

    fn spline_point(&self, state: &LinkState) -> Result<Vec3, LinkError> {
        let e = self
            .elements
            .get(self.active)
            .ok_or(LinkError::Uninitialized)?;
        let [u1, u2] = [e.u1(), e.u2()];
        let eta = (2. * (self.tau - u1) / (u2 - u1)) - 1.;
        e.section_point(eta, state)
    }

    // The offset of the active beam point from the outlet, in outlet axes.
    fn offset(&self, state: &LinkState) -> Result<Vec3, LinkError> {
        let b = self.body_csys(state)?;
        let arw = mat(b.rotation * self.csys.rotation);
        let s = self.spline_point(state)?;
        Ok(arw.transpose() * (s - b.transform_point(self.csys.position)))
    }

    /// The Y and Z offsets (m) that `ConstraintsBiLoad_C` loads, with a
    /// factor of one: the constraint violation.
    pub fn constraint_violation(&self, state: &LinkState) -> Result<[f64; 2], LinkError> {
        let r = self.offset(state)?;
        Ok([r.y, r.z])
    }

    /// `IntLoadConstraint_C`: `Qc += c C` for the two constraints at the start
    /// of `qc`, each clamped to `±clamp` when `clamp` is given. Nothing is
    /// added with `compiled_quirks`. Refuses a `qc` shorter than 2 or
    /// non-finite factors, leaving it unchanged.
    pub fn load_constraint_c(
        &self,
        state: &LinkState,
        qc: &mut [f64],
        c: f64,
        clamp: Option<f64>,
    ) -> Result<(), LinkError> {
        if qc.len() < 2 || !c.is_finite() || clamp.is_some_and(|k| k.is_nan()) {
            return Err(LinkError::Value);
        }
        let r = self.offset(state)? * c;
        if self.compiled_quirks {
            return Ok(());
        }
        let clamped = |x: f64| clamp.map_or(x, |k| x.max(-k).min(k));
        qc[0] += clamped(r.y);
        qc[1] += clamped(r.z);
        Ok(())
    }

    /// `LoadConstraintJacobians`: the two rows of the constraint Jacobian,
    /// three entries per node of the active element (the node speeds), then
    /// six for the body (its speed and its angular speed in body axes).
    pub fn jacobian(&self, state: &LinkState) -> Result<[Vec<f64>; 2], LinkError> {
        let b = self.body_csys(state)?;
        let e = self
            .elements
            .get(self.active)
            .ok_or(LinkError::Uninitialized)?;
        let aro = mat(self.csys.rotation);
        let aow = mat(b.rotation);
        let arw_t = (aow * aro).transpose();
        let s = self.spline_point(state)?;
        let jrb = aro.transpose() * star33(aow.transpose() * (s - b.position));
        let n = e.weights(self.tau)?;
        let mut rows = [Vec::new(), Vec::new()];
        for (k, row) in rows.iter_mut().enumerate() {
            for &w in &n {
                row.extend((0..3).map(|j| arw_t.0[k + 1][j] * w));
            }
            row.extend((0..3).map(|j| -arw_t.0[k + 1][j]));
            row.extend(jrb.0[k + 1]);
        }
        Ok(rows)
    }

    /// `IntStateScatterReactions`: the Y and Z reactions (N) from two
    /// multipliers.
    pub fn state_scatter_reactions(&mut self, l: &[f64]) -> Result<(), LinkError> {
        let [y, z] = <[f64; 2]>::try_from(l).map_err(|_| LinkError::Value)?;
        if !y.is_finite() || !z.is_finite() {
            return Err(LinkError::Value);
        }
        (self.react.y, self.react.z) = (y, z);
        Ok(())
    }

    /// `IntStateGatherReactions`.
    pub fn state_gather_reactions(&self) -> [f64; 2] {
        [self.react.y, self.react.z]
    }

    /// `ConstraintsFetch_react`: the reactions from the two multipliers times
    /// `factor`.
    pub fn constraints_fetch_react(&mut self, l: [f64; 2], factor: f64) -> Result<(), LinkError> {
        self.state_scatter_reactions(&[l[0] * factor, l[1] * factor])
    }

    /// `GetReactionOnSpline`: in outlet axes (N); X stays zero.
    pub fn reaction_on_spline(&self) -> Vec3 {
        self.react
    }

    /// `GetReactionOnBody`: the opposite of the reaction on the spline.
    pub fn reaction_on_body(&self) -> Vec3 {
        -self.react
    }

    /// `ArchiveOut`: the outlet (position and quaternion), the reaction, the
    /// knot parameter and the active element. The compiled method writes
    /// nothing (an empty body); the elements and the body are references
    /// that the owner stores.
    pub fn archive_out(&self) -> Vec<f64> {
        let (p, q, r) = (self.csys.position, self.csys.rotation, self.react);
        vec![
            p.x,
            p.y,
            p.z,
            q.w,
            q.x,
            q.y,
            q.z,
            r.x,
            r.y,
            r.z,
            self.tau,
            self.active as f64,
        ]
    }

    /// `ArchiveIn`: restores what [`Self::archive_out`] wrote; refuses a
    /// list of another length, a quaternion that is not unit or an active
    /// element outside the elements, leaving the link unchanged.
    pub fn archive_in(&mut self, data: &[f64]) -> Result<(), LinkError> {
        let d: [f64; 12] = data.try_into().map_err(|_| LinkError::Value)?;
        let csys = unit_csys(Coordsys::new(
            Vec3::new(d[0], d[1], d[2]),
            crate::math::Quat::new(d[3], d[4], d[5], d[6]),
        ))?;
        let react = finite(Vec3::new(d[7], d[8], d[9]))?;
        let active = d[11];
        if !d[10].is_finite()
            || active.fract() != 0.
            || active < 0.
            || active as usize >= self.elements.len().max(1)
        {
            return Err(LinkError::Value);
        }
        (self.csys, self.react, self.tau, self.active) = (csys, react, d[10], active as usize);
        Ok(())
    }
}
