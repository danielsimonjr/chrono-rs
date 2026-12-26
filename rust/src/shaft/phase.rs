//! Phase-aware ChShaftsGear and ChShaftsPlanetary for Chrono's linearized
//! implicit Euler path. The velocity-only and elastic links stay independent.
use super::{checkpoint::Train, valid_gear, valid_planetary, Error, Link, Shaft};
use crate::solver::Constraint;

/// Gear settings and the linearized implicit solver history.
#[derive(Clone, Copy, Debug)]
pub struct PhasedGear {
    pub(super) shafts: [usize; 2],
    pub(super) phases: [f64; 2],
    pub(super) ratio: f64,
    pub(super) avoid: bool,
    pub(super) compliant: bool,
    pub(super) stiffness: f64,
    pub(super) damping: f64,
    pub(super) previous: Option<f64>,
    pub(super) compliance: f64,
    pub(super) loads: [f64; 2],
}

#[derive(Clone, Copy, Debug)]
pub struct PhasedPlanetary {
    pub(super) shafts: [usize; 3],
    pub(super) phases: [f64; 3],
    pub(super) ratios: [f64; 3],
    pub(super) avoid: bool,
    pub(super) disabled: bool,
    pub(super) reaction: f64,
}

/// Changes to the two-shaft gear. All stiffness/damping setters enable
/// compliance and restore phase correction. Rigid retains tooth parameters.
#[derive(Clone, Copy, Debug)]
pub enum GearMode {
    Rigid,
    Compliant {
        enabled: bool,
        stiffness: f64,
        damping: f64,
    },
    Stiffness(f64),
    Damping(f64),
    Teeth {
        tangential: f64,
        radius: f64,
    },
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PhasedGearState {
    pub shafts: [usize; 2],
    pub ratio: f64,
    pub avoid_phase_drift: bool,
    pub compliant: bool,
    pub stiffness: f64,
    pub damping: f64,
    /// Position error in radians, with the sign of GetConstraintViolation.
    pub violation: f64,
    pub rate: f64,
    /// GetReaction1/2. These are only the multiplier contribution.
    pub reactions: [f64; 2],
    /// Additional explicit loads from IntLoadResidual_F in the last step.
    /// Add these to reactions to check momentum immediately after solving.
    pub loads: [f64; 2],
}

impl PhasedGearState {
    /// ChShaftsGear retains one row even when compliant.
    pub const BILATERAL_CONSTRAINTS: usize = 1;

    /// Signed tooth force at the output pitch radius in metres. In compliant
    /// mode Chrono uses the current spring and damper state, not the multiplier.
    pub fn tangential_force(self, radius: f64) -> Option<f64> {
        let torque = if self.compliant {
            -(self.stiffness * self.violation + self.damping * self.rate)
        } else {
            -self.reactions[1]
        };
        let force = torque / radius;
        (radius > 0. && radius.is_finite() && force.is_finite()).then_some(force)
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PhasedPlanetaryState {
    pub shafts: [usize; 3],
    pub ratios: [f64; 3],
    pub speeds: [f64; 3],
    pub ordinary: Option<f64>,
    pub avoid_phase_drift: bool,
    pub disabled: bool,
    pub violation: f64,
    pub rate: f64,
    /// As in GetReaction1/2 and GetTorqueReactionOn3, a disabled planetary
    /// can retain the previous multiplier. Train::reactions records zero
    /// transmitted torque during disabled steps.
    pub reactions: [f64; 3],
}

fn correction(error: f64, avoid: bool, dt: f64) -> f64 {
    if avoid {
        (error / dt).clamp(-0.6, 0.6)
    } else {
        0.
    }
}

impl PhasedGear {
    pub(super) fn valid(self, count: usize) -> bool {
        let [a, b] = self.shafts;
        a != b
            && a < count
            && b < count
            && self.phases.iter().all(|x| x.is_finite())
            && valid_gear(self.ratio, self.stiffness, self.damping)
            && self.previous.is_none_or(|x| x.is_finite() && x != 0.)
            && self.compliance.is_finite()
            && self.compliance >= 0.
            && self.loads.iter().all(|x| x.is_finite())
            && (self.previous.is_some() || (self.compliance == 0. && self.loads == [0.; 2]))
    }

    fn errors(self, shafts: &[Shaft]) -> Option<(f64, f64)> {
        let [a, b] = self.shafts.map(|i| shafts[i]);
        let violation = self.ratio * (a.angle - self.phases[0]) - (b.angle - self.phases[1]);
        let rate = self.ratio * a.speed - b.speed;
        (violation.is_finite() && rate.is_finite()).then_some((violation, rate))
    }

    pub(super) fn prepare(&mut self, shafts: &[Shaft], dt: f64) -> Result<Constraint, Error> {
        let [a, b] = self.shafts;
        let (violation, rate) = self.errors(shafts).ok_or(Error::Overflow)?;
        self.loads = [0.; 2];
        let bias = if self.compliant {
            // IntLoadResidual_F precedes LoadConstraintJacobians. On the
            // first step the old Jacobian is zero, even for nonzero slip.
            if let Some(previous) = self.previous {
                let torque = -(self.stiffness * violation + self.damping * rate);
                self.loads = [previous * torque, -torque];
            }
            self.compliance = 1. / (self.stiffness * (dt * dt) + self.damping * dt);
            if !(self.compliance > 0. && self.compliance.is_finite()) {
                return Err(Error::Overflow);
            }
            0.
        } else {
            correction(violation, self.avoid, dt)
        };
        self.previous = Some(self.ratio);
        let mut row = Constraint::bilateral(vec![(a, self.ratio), (b, -1.)], bias);
        // ChShaftsGear::SetRigid leaves the last KRM term on the row.
        row.compliance = self.compliance;
        Ok(row)
    }
}

impl PhasedPlanetary {
    /// ChShaftsPlanetary::Initialize: the present shaft angles have no violation and the recovery is on.
    pub(crate) fn from_angles(shafts: [usize; 3], phases: [f64; 3], ratios: [f64; 3]) -> Self {
        Self {
            shafts,
            phases,
            ratios,
            avoid: true,
            disabled: false,
            reaction: 0.,
        }
    }
    pub(super) fn valid(self, count: usize) -> bool {
        let [a, b, c] = self.shafts;
        valid_planetary(a, b, c, self.ratios, count)
            && self.phases.iter().all(|x| x.is_finite())
            && self.ratios.iter().all(|r| (r * self.reaction).is_finite())
    }
    fn violation(self, shafts: &[Shaft]) -> Option<f64> {
        let mut error = 0.;
        for ((id, phase), r) in self.shafts.into_iter().zip(self.phases).zip(self.ratios) {
            error += r * (shafts[id].angle - phase);
        }
        error.is_finite().then_some(error)
    }
    pub(super) fn bias(self, shafts: &[Shaft], dt: f64) -> Option<f64> {
        Some(correction(self.violation(shafts)?, self.avoid, dt))
    }
}

impl Train {
    /// Capture the current angles as the zero-violation configuration.
    pub fn add_phased_gear(&mut self, a: usize, b: usize, ratio: f64) -> Option<usize> {
        let gear = PhasedGear {
            shafts: [a, b],
            phases: [self.shafts.get(a)?.angle, self.shafts.get(b)?.angle],
            ratio,
            avoid: true,
            compliant: false,
            stiffness: 1e4,
            damping: 1.,
            previous: None,
            compliance: 0.,
            loads: [0.; 2],
        };
        if !gear.valid(self.shafts.len()) {
            return None;
        }
        let id = self.links.len();
        self.links.push(Link::PhasedGear(gear));
        Some(id)
    }
    /// Capture three assembly angles. Chrono starts with `[1, 1, 1]`.
    pub fn add_phased_planetary(&mut self, shafts: [usize; 3], ratios: [f64; 3]) -> Option<usize> {
        let [a, b, c] = shafts;
        let phases = [
            self.shafts.get(a)?.angle,
            self.shafts.get(b)?.angle,
            self.shafts.get(c)?.angle,
        ];
        let gear = PhasedPlanetary::from_angles(shafts, phases, ratios);
        if !gear.valid(self.shafts.len()) {
            return None;
        }
        let id = self.links.len();
        self.links.push(Link::PhasedPlanetary(gear));
        Some(id)
    }
    /// Restore the original phase with at most 0.6 rad/s correction.
    /// Applies to rigid gear rows and enabled planetaries.
    pub fn set_phase_correction(&mut self, id: usize, enabled: bool) -> bool {
        match self.links.get_mut(id) {
            Some(Link::PhasedGear(g)) => g.avoid = enabled,
            Some(Link::PhasedPlanetary(p)) => p.avoid = enabled,
            _ => return false,
        }
        true
    }
    pub fn set_gear_ratio(&mut self, id: usize, ratio: f64) -> bool {
        let Some(Link::PhasedGear(g)) = self.links.get_mut(id) else {
            return false;
        };
        if ratio == 0.
            || !ratio.is_finite()
            || self
                .reactions
                .get(id)
                .is_some_and(|r| !(r * ratio).is_finite())
        {
            return false;
        }
        g.ratio = ratio;
        true
    }
    /// Chrono retains its last compliance coefficient when switching
    /// back to rigid mode. This also retains the original assembly angles.
    pub fn set_gear_mode(&mut self, id: usize, mode: GearMode) -> bool {
        let Some(Link::PhasedGear(g)) = self.links.get_mut(id) else {
            return false;
        };
        let mut next = *g;
        next.avoid = true;
        next.compliant = true;
        match mode {
            GearMode::Rigid => {
                g.compliant = false;
                return true;
            }
            GearMode::Compliant {
                enabled,
                stiffness,
                damping,
            } => {
                next.compliant = enabled;
                next.stiffness = stiffness;
                next.damping = damping;
            }
            GearMode::Stiffness(k) => next.stiffness = k,
            GearMode::Damping(d) => next.damping = d,
            GearMode::Teeth { tangential, radius } => {
                if radius <= 0. {
                    return false;
                }
                next.stiffness = tangential * (radius * radius);
            }
        }
        if !next.valid(self.shafts.len()) {
            return false;
        }
        *g = next;
        true
    }
    pub fn set_planetary_ratios(&mut self, id: usize, ratios: [f64; 3]) -> bool {
        let Some(Link::PhasedPlanetary(p)) = self.links.get_mut(id) else {
            return false;
        };
        let next = PhasedPlanetary { ratios, ..*p };
        if !next.valid(self.shafts.len()) {
            return false;
        }
        *p = next;
        true
    }
    /// Ordinary (first shaft held) ratio of shaft 3 speed to shaft 2.
    pub fn set_planetary_ordinary(&mut self, id: usize, t: f64) -> bool {
        self.set_planetary_ratios(id, [1. - t, t, -1.])
    }
    pub fn set_planetary_disabled(&mut self, id: usize, disabled: bool) -> bool {
        let Some(Link::PhasedPlanetary(p)) = self.links.get_mut(id) else {
            return false;
        };
        p.disabled = disabled;
        true
    }
    pub fn phased_gear_state(&self, id: usize) -> Option<PhasedGearState> {
        let Link::PhasedGear(g) = *self.links.get(id)? else {
            return None;
        };
        if !g.valid(self.shafts.len()) {
            return None;
        }
        let (violation, rate) = g.errors(&self.shafts)?;
        let reaction = self.reactions.get(id).copied().unwrap_or_default();
        let reactions = [g.ratio * reaction, -reaction];
        if !reactions[0].is_finite() {
            return None;
        }
        Some(PhasedGearState {
            shafts: g.shafts,
            ratio: g.ratio,
            avoid_phase_drift: g.avoid,
            compliant: g.compliant,
            stiffness: g.stiffness,
            damping: g.damping,
            violation,
            rate,
            reactions,
            loads: g.loads,
        })
    }
    pub fn phased_planetary_state(&self, id: usize) -> Option<PhasedPlanetaryState> {
        let Link::PhasedPlanetary(p) = *self.links.get(id)? else {
            return None;
        };
        if !p.valid(self.shafts.len()) {
            return None;
        }
        let speeds = p.shafts.map(|i| self.shafts[i].speed);
        let rate = p
            .ratios
            .into_iter()
            .zip(speeds)
            .map(|(r, w)| r * w)
            .sum::<f64>();
        if !rate.is_finite() {
            return None;
        }
        let ordinary = -p.ratios[1] / p.ratios[2];
        Some(PhasedPlanetaryState {
            shafts: p.shafts,
            ratios: p.ratios,
            speeds,
            ordinary: ordinary.is_finite().then_some(ordinary),
            avoid_phase_drift: p.avoid,
            disabled: p.disabled,
            violation: p.violation(&self.shafts)?,
            rate,
            reactions: p.ratios.map(|r| r * p.reaction),
        })
    }
}
