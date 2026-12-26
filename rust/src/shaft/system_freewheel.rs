//! ChShaftsFreewheel as the row of a system with any solver: with a linear solver, which has no bounds, the freewheel is
//! engaged or free for a whole step.

use super::{freewheel, Link, Shaft};

/// The solver of the system, as the freewheel tells them apart.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FreewheelSolver {
    /// A solver of variational inequalities, which bounds the reaction within the step.
    Vi,
    /// An iterative linear solver.
    Iterative,
    /// A direct linear solver, for which an engaged freewheel is slightly compliant.
    Direct,
}

impl FreewheelSolver {
    /// All solvers; the index is the code of the Wasm interface.
    pub const ALL: [Self; 3] = [Self::Vi, Self::Iterative, Self::Direct];
}

/// The compliance of an engaged freewheel with a direct solver, relative to the inverse inertias of its shafts.
const ENGAGED_COMPLIANCE: f64 = 1e-8;

/// The row of a freewheel between shaft 1 and shaft 2 and its decision for the present step.
#[derive(Clone, Copy, Debug)]
pub struct SystemFreewheel {
    // The ratchet, with its record.
    wheel: Link,
    forward: bool,
    jamming: bool,
    linear: bool,
    direct: bool,
    engaged: bool,
    pulled: bool,
    hold: f64,
    tooth: f64,
    decision_time: Option<f64>,
    reaction: f64,
    inverse_inertia: f64,
}

impl SystemFreewheel {
    /// `Initialize` of a freewheel in which shaft 1 turns freely `forward` relative to shaft 2, with the angle `pitch`
    /// between teeth (zero for the jamming mode) and the `phase` of the first tooth (rad). `compiled_quirks` finds the
    /// last tooth as [Link::freewheel_compiled]. The record starts at the first [Self::setup]. None for a value that
    /// is not valid.
    pub fn new(forward: bool, pitch: f64, phase: f64, compiled_quirks: bool) -> Option<Self> {
        let wheel = Link::Freewheel {
            a: 0,
            b: 1,
            forward,
            pitch,
            phase,
            record: None,
            compiled_quirks,
        };
        freewheel::valid(pitch, phase, None).then_some(Self {
            wheel,
            forward,
            jamming: pitch == 0.,
            linear: false,
            direct: false,
            engaged: false,
            pulled: false,
            hold: 0.,
            tooth: 0.,
            decision_time: None,
            reaction: 0.,
            inverse_inertia: 0.,
        })
    }

    /// `Setup` at the state of the shafts at the start of the step from `time` with the step size `dt`: move the record and,
    /// once for each time, decide whether the freewheel is engaged. It engages when the backlash closes within the step,
    /// and it is released when its reaction pulled in the last two steps. Returns whether the row changed, for which the
    /// system sets up its solver again. None, unchanged, for a shaft, time or step that is not valid.
    pub fn setup(
        &mut self,
        time: f64,
        dt: f64,
        shafts: &[Shaft; 2],
        solver: FreewheelSolver,
    ) -> Option<bool> {
        let [s1, s2] = shafts;
        if !time.is_finite() || !dt.is_finite() || dt < 0. || !s1.valid() || !s2.valid() {
            return None;
        }
        let relative = s1.angle - s2.angle;
        let (reached, gap) = freewheel::evaluate(self.wheel, relative)?;
        let mut next = *self;
        if let Link::Freewheel { record, .. } = &mut next.wheel {
            *record = Some(reached);
        }
        next.tooth = relative - gap;
        let weight = |s: &Shaft| if s.fixed { 0. } else { 1. / s.inertia };
        next.inverse_inertia = weight(s1) + weight(s2);
        if !next.tooth.is_finite() || !next.inverse_inertia.is_finite() {
            return None;
        }
        let was_free = self.is_free();
        if self.decision_time != Some(time) {
            next.decision_time = Some(time);
            next.linear = solver != FreewheelSolver::Vi;
            next.direct = solver == FreewheelSolver::Direct;
            next.decide(relative, dt * (s1.speed - s2.speed));
        }
        *self = next;
        Some(self.is_free() != was_free)
    }

    /// Decide at the relative rotation, which changes by `travel` in the step.
    fn decide(&mut self, relative: f64, travel: f64) {
        if !self.linear {
            (self.engaged, self.pulled) = (false, false);
            return;
        }
        // A wheel that a VI solver stepped last is not engaged.
        let dir = if self.forward { 1. } else { -1. };
        if !self.engaged {
            let hold = if self.jamming { relative } else { self.tooth };
            self.engaged = dir * (relative - hold) <= -dir * travel;
            self.pulled = false;
            if self.engaged {
                self.hold = hold;
            }
        } else {
            // One step is not enough: the reaction can alternate in sign for a few steps after the freewheel engages.
            let pulled = dir * self.reaction < 0.;
            self.engaged = !(pulled && self.pulled);
            self.pulled = pulled;
        }
        if !self.engaged {
            (self.reaction, self.pulled) = (0., false);
        }
    }

    /// `IsEngaged` in the present step; false with a VI solver.
    pub fn is_engaged(&self) -> bool {
        self.linear && self.engaged
    }

    /// The private `IsFree`: free in the present step with a linear solver, the row then being inert.
    pub fn is_free(&self) -> bool {
        self.linear && !self.engaged
    }

    /// The largest relative rotation at the start of a step (the smallest if free backward); None before the first
    /// [Self::setup].
    pub fn record(&self) -> Option<f64> {
        match self.wheel {
            Link::Freewheel { record, .. } => record,
            _ => None,
        }
    }

    /// `LoadConstraintJacobians`: the row on the speeds of shaft 1 and 2, zero for a free wheel.
    pub fn load_constraint_jacobians(&self) -> [f64; 2] {
        if self.is_free() {
            [0.; 2]
        } else {
            [1., -1.]
        }
    }

    /// The compliance that `LoadConstraintJacobians` gives the row: 1 for a free wheel, whose multiplier is then zero, a
    /// small one when engaged with a direct solver, else 0.
    pub fn compliance(&self) -> f64 {
        if self.is_free() {
            1.
        } else if self.direct {
            ENGAGED_COMPLIANCE * self.inverse_inertia
        } else {
            0.
        }
    }

    /// The bounds of the multiplier with a VI solver: it pushes shaft 1 only in its free direction.
    pub fn bounds(&self) -> [f64; 2] {
        if self.forward {
            [0., 1e20]
        } else {
            [-1e20, 0.]
        }
    }

    /// `IntLoadConstraint_C`: `c` times the violation at the `relative` rotation of the shafts, on the blocked side within
    /// ±`recovery_clamp` when `do_clamp`.
    pub fn int_load_constraint_c(
        &self,
        relative: f64,
        c: f64,
        do_clamp: bool,
        recovery_clamp: f64,
    ) -> f64 {
        let violation = match (self.linear, self.engaged) {
            (true, true) => relative - self.hold,
            (true, false) => 0.,
            _ if self.jamming => 0.,
            _ => relative - self.tooth,
        };
        let value = c * violation;
        match (do_clamp, self.forward) {
            (false, _) => value,
            (true, true) => value.max(-recovery_clamp),
            (true, false) => value.min(recovery_clamp),
        }
    }

    /// `IntStateScatterReactions`: take the multiplier; a free wheel has none. False, unchanged, for a value that is not
    /// finite.
    pub fn int_state_scatter_reactions(&mut self, multiplier: f64) -> bool {
        if multiplier.is_finite() {
            self.reaction = if self.is_free() { 0. } else { multiplier };
        }
        multiplier.is_finite()
    }

    /// `GetReaction1` and `GetReaction2`: the torque on shaft 1 and on shaft 2 (N·m).
    pub fn reactions(&self) -> [f64; 2] {
        [self.reaction, -self.reaction]
    }
}
