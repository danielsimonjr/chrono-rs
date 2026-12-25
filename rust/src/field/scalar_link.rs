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
use crate::math::Frame;

/// One ChLinkField or ChLinkFieldField.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ScalarFieldLink {
    link: TemperatureLink,
    react: f64,
    rhs: f64,
    time: f64,
}

impl ScalarFieldLink {
    /// Values of [Self::archive_out].
    pub const ARCHIVE_SIZE: usize = 3;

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
        };
        new.value(fields)?;
        Ok(new)
    }

    /// The nodes and the offset of the link.
    pub fn link(&self) -> TemperatureLink {
        self.link
    }

    /// Update: stores the time at which the offset is evaluated.
    pub fn update(&mut self, time: f64) -> Result<(), Error> {
        if !time.is_finite() {
            return Err(Error::InvalidInput);
        }
        self.time = time;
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
        Ok(self.link.violation(value, self.time, compiled_quirks))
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
        let mut load =
            self.link.violation(value, self.time, false) * if velocity { c_vel } else { c };
        let ignored = compiled_quirks && matches!(self.link, TemperatureLink::Node { .. });
        if let Some(r) = clamp.filter(|_| !ignored) {
            load = load.clamp(-r, r);
        }
        *qc.get_mut(off).ok_or(Error::OutOfRange)? += load;
        Ok(())
    }

    // ∂C/∂t: the offset moves against the state.
    fn ct(&self) -> f64 {
        -self.link.offset().1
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
        *qc.get_mut(off).ok_or(Error::OutOfRange)? += if velocity { c_vel } else { c } * self.ct();
        Ok(())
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
        self.rhs += factor * self.constraint_violation(fields, compiled_quirks)?;
        Ok(())
    }

    /// ConstraintsBiLoad_Ct: right-hand side += factor ∂C/∂t.
    pub fn bi_load_ct(&mut self, factor: f64) {
        self.rhs += factor * self.ct();
    }

    /// GetReactionOnNode, or GetReactionOnNode1 of a pair: what the
    /// constraint adds to the equation of the first node, + `react`, since
    /// the residual takes Cqᵀ L. The class of one node returns the opposite
    /// (ChLinkFieldNode.h:79); `compiled_quirks` repeats that.
    /// GetReactionOnNode2 is the opposite of the value of a pair.
    pub fn reaction_on_node(&self, compiled_quirks: bool) -> f64 {
        match self.link {
            TemperatureLink::Node { .. } if compiled_quirks => -self.react,
            _ => self.react,
        }
    }

    /// GetReaction1 along x: the multiplier `react`; GetReaction2 is its
    /// opposite.
    pub fn reaction(&self) -> f64 {
        self.react
    }

    /// IntStateScatterReactions, from the multiplier of the link.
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
        self.react = react;
        Ok(())
    }
}
