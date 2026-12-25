//! ChLinkField and ChLinkFieldField of src/chrono/fea/multiphysics as single
//! links on `NodeField`s: the constraint terms that a solver loads, the
//! frames and the saved state. [ThermalModel](super::thermal_model::ThermalModel)
//! solves the same [TemperatureLink]s inside its Newton loop.
//!
//! The fields are arguments of each call, as the link reads them through
//! pointers in the class: the first holds the node of a
//! [TemperatureLink::Node] or node a of a [TemperatureLink::Pair], the
//! second node b. Where every field of the link is first order (temperature,
//! electric potential) the constraint is on StateDt and takes the factor
//! `c_vel`; otherwise it is on State and takes `c`.
use super::node_field::{Error, NodeField};
use super::thermal_model::TemperatureLink;
use crate::functions::ScalarFunction;
use crate::math::Frame;

/// One ChLinkField or ChLinkFieldField. Clone keeps the nodes; the compiled
/// copy constructors (ChLinkFieldNode.cpp:31 and :234) keep only the offset
/// function and the reaction, so that every call of a copied link that reads
/// a field goes through a null pointer.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ScalarFieldLink {
    link: TemperatureLink,
    react: f64,
    rhs: f64,
    time: f64,
    // Value and derivative at `time` of an offset function other than the
    // ramp of `link`.
    function: Option<[f64; 2]>,
    jacobian: [f64; 2],
    multiplier: f64,
}

impl ScalarFieldLink {
    /// Values of [Self::archive_out].
    pub const ARCHIVE_SIZE: usize = 3;
    /// GetNumConstraintsBilateral.
    pub const NUM_CONSTRAINTS_BILATERAL: usize = 1;

    /// Initialize and SetOffset. Refused for a node its field does not
    /// hold, a field with more than one state per node, a pair of one node
    /// with itself in the same field kind or a nonfinite offset.
    pub fn new(link: TemperatureLink, fields: [&NodeField; 2]) -> Result<Self, Error> {
        let (offset, rate) = link.offset();
        if !(offset.is_finite() && rate.is_finite()) {
            return Err(Error::InvalidInput);
        }
        if let TemperatureLink::Pair { a, b, .. } = link {
            if a == b && fields[0].kind() == fields[1].kind() {
                return Err(Error::InvalidInput);
            }
        }
        let new = Self {
            link,
            react: 0.,
            rhs: 0.,
            time: 0.,
            function: None,
            jacobian: [0.; 2],
            multiplier: 0.,
        };
        new.value(fields)?;
        Ok(new)
    }

    /// The nodes and the offset of the link.
    pub fn link(&self) -> TemperatureLink {
        self.link
    }

    /// GetNumAffectedCoords: 1, or 2 for a pair.
    pub fn num_affected_coords(&self) -> usize {
        self.link.terms(0.).1
    }

    /// Update: stores the time at which the offset is evaluated, here the
    /// ramp of [Self::link].
    pub fn update(&mut self, time: f64) -> Result<(), Error> {
        if !time.is_finite() {
            return Err(Error::InvalidInput);
        }
        (self.time, self.function) = (time, None);
        Ok(())
    }

    /// SetOffset(ChFunction) and Update(time): GetVal and GetDer of
    /// `offset` at the time replace the ramp of [Self::link] until the next
    /// update. The function stays with the caller; [Self::archive_out] saves
    /// the ramp.
    pub fn update_function(
        &mut self,
        time: f64,
        offset: &(impl ScalarFunction + ?Sized),
    ) -> Result<(), Error> {
        self.update_offset(time, offset.value(time), offset.first(time))
    }

    /// [Self::update_function] from the value of the offset at `time` and
    /// its derivative.
    pub fn update_offset(&mut self, time: f64, value: f64, rate: f64) -> Result<(), Error> {
        if ![time, value, rate].iter().all(|v| v.is_finite()) {
            return Err(Error::InvalidInput);
        }
        (self.time, self.function) = (time, Some([value, rate]));
        Ok(())
    }

    /// GetChTime.
    pub fn time(&self) -> f64 {
        self.time
    }

    // Cq times the constrained state, and whether it is at velocity level.
    fn value(&self, fields: [&NodeField; 2]) -> Result<(f64, bool), Error> {
        let (terms, count, _) = self.link.terms(self.time);
        let parts = || terms[..count].iter().zip(fields);
        let velocity = parts().all(|(_, f)| f.kind().is_first_order());
        let mut sum = 0.;
        for (&(node, q), field) in parts() {
            let data = field.node_data(node).ok_or(Error::UnknownNode)?;
            let state = if velocity {
                data.state_dt()
            } else {
                data.state()
            };
            let &[value] = state else {
                return Err(Error::WrongKind);
            };
            sum += q * value;
        }
        Ok((sum, velocity))
    }

    /// GetConstraintViolation: T − offset, or T(a) − T(b) − offset; with
    /// `compiled_quirks` the pair adds the offset, as
    /// [TemperatureLink::violation].
    pub fn constraint_violation(
        &self,
        fields: [&NodeField; 2],
        compiled_quirks: bool,
    ) -> Result<f64, Error> {
        let (value, _) = self.value(fields)?;
        Ok(self.violation(value, compiled_quirks))
    }

    fn violation(&self, value: f64, compiled_quirks: bool) -> f64 {
        match (self.function, self.link) {
            (None, link) => link.violation(value, self.time, compiled_quirks),
            (Some([f, _]), TemperatureLink::Pair { .. }) if compiled_quirks => value + f,
            (Some([f, _]), _) => value - f,
        }
    }

    /// IntLoadConstraint_C: Qc += c C at `off`, with c_vel in place of c at
    /// the velocity level, clamped to ± `recovery_clamp` when `clamp` is set.
    /// The compiled ChLinkField ignores the clamp (ChLinkFieldNode.cpp:130, a
    /// comment in place of the code of ChLinkFieldField); `compiled_quirks`
    /// repeats that.
    #[allow(clippy::too_many_arguments)]
    pub fn load_constraint_c(
        &self,
        fields: [&NodeField; 2],
        off: usize,
        qc: &mut [f64],
        c: f64,
        c_vel: f64,
        clamp: Option<f64>,
        compiled_quirks: bool,
    ) -> Result<(), Error> {
        let (value, velocity) = self.value(fields)?;
        if !clamp.is_none_or(|r| r >= 0.) {
            return Err(Error::InvalidInput);
        }
        let mut load = self.violation(value, false) * if velocity { c_vel } else { c };
        let ignored = compiled_quirks && matches!(self.link, TemperatureLink::Node { .. });
        if let Some(r) = clamp.filter(|_| !ignored) {
            load = load.clamp(-r, r);
        }
        add(qc, off, load)
    }

    // ∂C/∂t: the offset moves against the state.
    fn ct(&self) -> f64 {
        -self.function.map_or(self.link.offset().1, |f| f[1])
    }

    /// IntLoadConstraint_Ct: Qc += c ∂C/∂t at `off`, with c_vel in place
    /// of c at the velocity level.
    pub fn load_constraint_ct(
        &self,
        fields: [&NodeField; 2],
        off: usize,
        qc: &mut [f64],
        c: f64,
        c_vel: f64,
    ) -> Result<(), Error> {
        let (_, velocity) = self.value(fields)?;
        add(qc, off, if velocity { c_vel } else { c } * self.ct())
    }

    /// LoadConstraintJacobians: Cq is 1 at the node, or 1 and −1 at the
    /// nodes of a pair. Returned and stored for [Self::load_residual_cql].
    pub fn load_constraint_jacobians(&mut self) -> &[f64] {
        let (terms, count, _) = self.link.terms(0.);
        for (cq, (_, q)) in self.jacobian.iter_mut().zip(&terms[..count]) {
            *cq = *q;
        }
        &self.jacobian[..count]
    }

    /// IntLoadResidual_CqL: R += c Cqᵀ L with the multiplier at `off_l` and
    /// the nodes at their GetOffset_w, a fixed node left out. Cq is zero
    /// before [Self::load_constraint_jacobians], as in the class. Refused,
    /// with R unchanged, out of range, for a node without an offset (its
    /// field was not set up) and for a result that is not finite.
    pub fn load_residual_cql(
        &self,
        fields: [&NodeField; 2],
        off_l: usize,
        r: &mut [f64],
        l: &[f64],
        c: f64,
    ) -> Result<(), Error> {
        let load = l.get(off_l).ok_or(Error::OutOfRange)? * c;
        let (terms, count, _) = self.link.terms(0.);
        let mut parts = [None; 2];
        for (k, (&(node, _), field)) in terms[..count].iter().zip(fields).enumerate() {
            let data = field.node_data(node).ok_or(Error::UnknownNode)?;
            if data.is_fixed() {
                continue;
            }
            let off = data.offset_vel_level().ok_or(Error::OutOfRange)?;
            let value = r.get(off).ok_or(Error::OutOfRange)? + self.jacobian[k] * load;
            if !value.is_finite() {
                return Err(Error::InvalidInput);
            }
            parts[k] = Some((off, self.jacobian[k] * load));
        }
        for (off, part) in parts.into_iter().flatten() {
            r[off] += part;
        }
        Ok(())
    }

    /// IntToDescriptor: the multiplier from L and the right-hand side from
    /// Qc, both at `off`.
    pub fn to_descriptor(&mut self, off: usize, l: &[f64], qc: &[f64]) -> Result<(), Error> {
        let (Some(&l), Some(&q)) = (l.get(off), qc.get(off)) else {
            return Err(Error::OutOfRange);
        };
        if !(l.is_finite() && q.is_finite()) {
            return Err(Error::InvalidInput);
        }
        (self.multiplier, self.rhs) = (l, q);
        Ok(())
    }

    /// IntFromDescriptor: the multiplier into L at `off`.
    pub fn from_descriptor(&self, off: usize, l: &mut [f64]) -> Result<(), Error> {
        *l.get_mut(off).ok_or(Error::OutOfRange)? = self.multiplier;
        Ok(())
    }

    /// ConstraintsFetch_react: the reaction is the multiplier times
    /// `factor`.
    pub fn fetch_react(&mut self, factor: f64) -> Result<(), Error> {
        self.set_reaction(self.multiplier * factor)
    }

    /// The right-hand side of the constraint.
    pub fn right_hand_side(&self) -> f64 {
        self.rhs
    }

    /// ConstraintsBiReset.
    pub fn bi_reset(&mut self) {
        self.rhs = 0.;
    }

    /// ConstraintsBiLoad_C: right-hand side += factor C, with the violation
    /// of [Self::constraint_violation]. The class reads no clamp here.
    pub fn bi_load_c(
        &mut self,
        fields: [&NodeField; 2],
        factor: f64,
        compiled_quirks: bool,
    ) -> Result<(), Error> {
        let load = factor * self.constraint_violation(fields, compiled_quirks)?;
        self.add_rhs(load)
    }

    /// ConstraintsBiLoad_Ct: right-hand side += factor ∂C/∂t.
    pub fn bi_load_ct(&mut self, factor: f64) -> Result<(), Error> {
        self.add_rhs(factor * self.ct())
    }

    fn add_rhs(&mut self, load: f64) -> Result<(), Error> {
        let rhs = self.rhs + load;
        if !rhs.is_finite() {
            return Err(Error::InvalidInput);
        }
        self.rhs = rhs;
        Ok(())
    }

    /// GetReactionOnNode, or GetReactionOnNode1 of a pair: what the
    /// constraint adds to the equation of the first node, + `react`, since
    /// the residual takes Cqᵀ L. The class of one node returns the opposite
    /// (ChLinkFieldNode.h:79); `compiled_quirks` repeats that.
    pub fn reaction_on_node(&self, compiled_quirks: bool) -> f64 {
        match self.link {
            TemperatureLink::Node { .. } if compiled_quirks => -self.react,
            _ => self.react,
        }
    }

    /// GetReactionOnNode2: the opposite of the value of the first node; None
    /// for a link of one node.
    pub fn reaction_on_node2(&self) -> Option<f64> {
        matches!(self.link, TemperatureLink::Pair { .. }).then_some(-self.react)
    }

    /// GetReaction1 along x: the multiplier `react`; GetReaction2 is its
    /// opposite.
    pub fn reaction(&self) -> f64 {
        self.react
    }

    /// IntStateGatherReactions.
    pub fn state_gather_reactions(&self, off: usize, l: &mut [f64]) -> Result<(), Error> {
        *l.get_mut(off).ok_or(Error::OutOfRange)? = self.react;
        Ok(())
    }

    /// IntStateScatterReactions.
    pub fn state_scatter_reactions(&mut self, off: usize, l: &[f64]) -> Result<(), Error> {
        self.set_reaction(*l.get(off).ok_or(Error::OutOfRange)?)
    }

    /// Sets the reaction to a finite value.
    pub fn set_reaction(&mut self, react: f64) -> Result<(), Error> {
        if !react.is_finite() {
            return Err(Error::InvalidInput);
        }
        self.react = react;
        Ok(())
    }

    /// GetFrame1Abs: the identity, since a scalar field has no direction.
    pub fn frame1_abs(&self) -> Frame {
        Frame::default()
    }

    /// GetFrame2Abs: the identity.
    pub fn frame2_abs(&self) -> Frame {
        Frame::default()
    }

    /// ArchiveOut: the offset, its rate and the reaction. The compiled
    /// method writes nothing (an empty body); the nodes and the fields are
    /// references that the owner stores.
    pub fn archive_out(&self) -> [f64; Self::ARCHIVE_SIZE] {
        let (offset, rate) = self.link.offset();
        [offset, rate, self.react]
    }

    /// ArchiveIn: restores what [Self::archive_out] wrote; refuses a list
    /// of another length or a nonfinite value, leaving the link unchanged.
    pub fn archive_in(&mut self, data: &[f64]) -> Result<(), Error> {
        let &[new_offset, new_rate, react] = data else {
            return Err(Error::InvalidInput);
        };
        if !data.iter().all(|v| v.is_finite()) {
            return Err(Error::InvalidInput);
        }
        match &mut self.link {
            TemperatureLink::Node { offset, rate, .. }
            | TemperatureLink::Pair { offset, rate, .. } => {
                (*offset, *rate) = (new_offset, new_rate);
            }
        }
        (self.react, self.function) = (react, None);
        Ok(())
    }
}

// target[off] += load, refused where the sum is not finite.
fn add(target: &mut [f64], off: usize, load: f64) -> Result<(), Error> {
    let entry = target.get_mut(off).ok_or(Error::OutOfRange)?;
    let sum = *entry + load;
    if !sum.is_finite() {
        return Err(Error::InvalidInput);
    }
    *entry = sum;
    Ok(())
}
