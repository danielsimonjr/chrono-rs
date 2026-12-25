//! Spring, damper and actuator terms of one link coordinate, following
//! `src/chrono/physics/ChLinkForce.cpp`. A term is a function of the link
//! coordinate `x` (m or rad), its rate `x_dt` (m/s or rad/s) and the time `t` (s).
//! Forces are in N and torques in N m. An invalid value is rejected and leaves
//! the term unchanged; an evaluation with a non-finite argument returns `None`.

use crate::loads::Modulation;

/// Actuator force, spring and damper of one relative coordinate (ChLinkForce).
///
/// `force_torque` returns `F * Fmod(t) - K * Kmod(x) * x - R * Rmod(x) * x_dt`.
/// The spring and damper modulations are functions of the coordinate; the
/// actuator modulation is a function of time. A term that is not active returns
/// zero. A new term is inactive, has zero coefficients, and does not modulate.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LinkForce {
    active: bool,
    force: f64,
    stiffness: f64,
    damping: f64,
    force_modulation: Modulation,
    stiffness_modulation: Modulation,
    damping_modulation: Modulation,
}

impl Default for LinkForce {
    fn default() -> Self {
        Self {
            active: false,
            force: 0.,
            stiffness: 0.,
            damping: 0.,
            force_modulation: Modulation::Constant(1.),
            stiffness_modulation: Modulation::Constant(1.),
            damping_modulation: Modulation::Constant(1.),
        }
    }
}

fn valid(value: Modulation) -> bool {
    let finite = |values: &[f64]| values.iter().all(|v| v.is_finite());
    match value {
        Modulation::Constant(v) => finite(&[v]),
        Modulation::Ramp { intercept, slope } => finite(&[intercept, slope]),
        Modulation::Sine {
            amplitude,
            frequency_hz,
            phase,
            shift,
        } => finite(&[amplitude, frequency_hz, phase, shift]),
        Modulation::SineStep {
            start,
            end,
            from,
            to,
        } => finite(&[start, end, from, to]) && end > start,
    }
}

pub(super) fn valid_modulation(value: Modulation) -> bool {
    valid(value)
}

impl LinkForce {
    /// Inactive term with zero coefficients (ChLinkForce::ChLinkForce).
    pub fn new() -> Self {
        Self::default()
    }

    /// ChLinkForce::IsActive.
    pub fn is_active(&self) -> bool {
        self.active
    }

    /// ChLinkForce::SetActive.
    pub fn set_active(&mut self, active: bool) {
        self.active = active;
    }

    /// Impressed force in N, or torque in N m (ChLinkForce::GetActuatorForceTorque).
    pub fn actuator_force_torque(&self) -> f64 {
        self.force
    }

    /// ChLinkForce::SetActuatorForceTorque. A non-finite value is rejected.
    pub fn set_actuator_force_torque(&mut self, force: f64) -> bool {
        force.is_finite() && {
            self.force = force;
            true
        }
    }

    /// Stiffness in N/m, or N m/rad (ChLinkForce::GetSpringCoefficient).
    pub fn spring_coefficient(&self) -> f64 {
        self.stiffness
    }

    /// ChLinkForce::SetSpringCoefficient. A non-finite value is rejected.
    pub fn set_spring_coefficient(&mut self, stiffness: f64) -> bool {
        stiffness.is_finite() && {
            self.stiffness = stiffness;
            true
        }
    }

    /// Damping in N s/m, or N m s/rad (ChLinkForce::GetDampingCoefficient).
    pub fn damping_coefficient(&self) -> f64 {
        self.damping
    }

    /// ChLinkForce::SetDampingCoefficient. A non-finite value is rejected.
    pub fn set_damping_coefficient(&mut self, damping: f64) -> bool {
        damping.is_finite() && {
            self.damping = damping;
            true
        }
    }

    /// Time modulation of the impressed force (ChLinkForce::GetActuatorModulation).
    pub fn actuator_modulation(&self) -> Modulation {
        self.force_modulation
    }

    /// Modulation of the stiffness along the coordinate (ChLinkForce::GetSpringModulation).
    pub fn spring_modulation(&self) -> Modulation {
        self.stiffness_modulation
    }

    /// Modulation of the damping along the coordinate (ChLinkForce::GetDamperModulation).
    pub fn damper_modulation(&self) -> Modulation {
        self.damping_modulation
    }

    /// ChLinkForce::SetActuatorModulation. An invalid function is rejected.
    pub fn set_actuator_modulation(&mut self, value: Modulation) -> bool {
        valid(value) && {
            self.force_modulation = value;
            true
        }
    }

    /// ChLinkForce::SetSpringModulation. An invalid function is rejected.
    pub fn set_spring_modulation(&mut self, value: Modulation) -> bool {
        valid(value) && {
            self.stiffness_modulation = value;
            true
        }
    }

    /// ChLinkForce::SetDamperModulation. An invalid function is rejected.
    pub fn set_damper_modulation(&mut self, value: Modulation) -> bool {
        valid(value) && {
            self.damping_modulation = value;
            true
        }
    }

    /// Spring coefficient `K * Kmod(x)` in N/m (ChLinkForce::GetCurrentSpringCoefficient).
    pub fn current_spring_coefficient(&self, x: f64, x_dt: f64, t: f64) -> Option<f64> {
        if ![x, x_dt, t].iter().all(|v| v.is_finite()) {
            return None;
        }
        if !self.active {
            return Some(0.);
        }
        Some(self.stiffness * self.stiffness_modulation.value(x)?)
    }

    /// Damping coefficient `R * Rmod(x)` (ChLinkForce::GetCurrentDampingCoefficient).
    pub fn current_damping_coefficient(&self, x: f64, x_dt: f64, t: f64) -> Option<f64> {
        if ![x, x_dt, t].iter().all(|v| v.is_finite()) {
            return None;
        }
        if !self.active {
            return Some(0.);
        }
        Some(self.damping * self.damping_modulation.value(x)?)
    }

    /// Impressed term `F * Fmod(t)` (ChLinkForce::GetCurrentActuatorForceTorque).
    pub fn current_actuator_force_torque(&self, x: f64, x_dt: f64, t: f64) -> Option<f64> {
        if ![x, x_dt, t].iter().all(|v| v.is_finite()) {
            return None;
        }
        if !self.active {
            return Some(0.);
        }
        Some(self.force * self.force_modulation.value(t)?)
    }

    /// Total force or torque (ChLinkForce::GetForceTorque).
    pub fn force_torque(&self, x: f64, x_dt: f64, t: f64) -> Option<f64> {
        if ![x, x_dt, t].iter().all(|v| v.is_finite()) {
            return None;
        }
        if !self.active {
            return Some(0.);
        }
        let total = self.current_actuator_force_torque(x, x_dt, t)?
            - self.current_spring_coefficient(x, x_dt, t)? * x
            - self.current_damping_coefficient(x, x_dt, t)? * x_dt;
        total.is_finite().then_some(total)
    }
}

impl LinkForce {
    pub(crate) fn write(&self, w: &mut crate::archive::Writer) -> Option<()> {
        w.bool(self.active)?;
        for value in [self.force, self.stiffness, self.damping] {
            w.f64(value)?;
        }
        for modulation in [
            self.force_modulation,
            self.stiffness_modulation,
            self.damping_modulation,
        ] {
            modulation.write(w)?;
        }
        Some(())
    }

    pub(crate) fn read(r: &mut crate::archive::Reader<'_>) -> Option<Self> {
        let mut term = Self::new();
        term.set_active(r.bool()?);
        let ok = term.set_actuator_force_torque(r.f64()?)
            && term.set_spring_coefficient(r.f64()?)
            && term.set_damping_coefficient(r.f64()?)
            && term.set_actuator_modulation(Modulation::read(r)?)
            && term.set_spring_modulation(Modulation::read(r)?)
            && term.set_damper_modulation(Modulation::read(r)?);
        ok.then_some(term)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn write_and_read_round_trip_every_setting() {
        // ChLinkForce::ArchiveOut and ArchiveIn: the flag, the three coefficients and the three modulations.
        let mut f = LinkForce::new();
        f.set_active(true);
        assert!(f.set_actuator_force_torque(-2.5));
        assert!(f.set_spring_coefficient(40.));
        assert!(f.set_damping_coefficient(0.75));
        assert!(f.set_damper_modulation(Modulation::Sine {
            amplitude: 0.5,
            frequency_hz: 2.,
            phase: 0.1,
            shift: 1.
        }));
        let mut w = crate::archive::Writer::new(*b"LFRC");
        f.write(&mut w).unwrap();
        let bytes = w.finish();
        let mut r = crate::archive::Reader::new(&bytes, *b"LFRC").unwrap();
        assert_eq!(LinkForce::read(&mut r), Some(f));
        assert!(r.done());
        // A truncated record reads as nothing.
        let mut short = crate::archive::Reader::new(&bytes[..bytes.len() - 8], *b"LFRC");
        assert!(short.as_mut().and_then(LinkForce::read).is_none());
    }

    #[test]
    fn inactive_term_is_zero_and_active_term_sums_three_parts() {
        let mut f = LinkForce::new();
        assert!(f.set_actuator_force_torque(3.));
        assert!(f.set_spring_coefficient(10.));
        assert!(f.set_damping_coefficient(2.));
        assert_eq!(f.force_torque(1., 1., 0.), Some(0.));
        f.set_active(true);
        assert_eq!(f.force_torque(0.5, 0.25, 7.), Some(3. - 5. - 0.5));
        assert!(f.set_spring_modulation(Modulation::Ramp {
            intercept: 1.,
            slope: 2.
        }));
        assert_eq!(f.current_spring_coefficient(0.5, 0., 0.), Some(20.));
        assert!(f.set_actuator_modulation(Modulation::Ramp {
            intercept: 0.,
            slope: 0.5
        }));
        assert_eq!(f.current_actuator_force_torque(0., 0., 4.), Some(6.));
    }

    #[test]
    fn invalid_values_leave_the_term_unchanged() {
        let mut f = LinkForce::new();
        let before = f;
        assert!(!f.set_spring_coefficient(f64::NAN));
        assert!(!f.set_damping_coefficient(f64::INFINITY));
        assert!(!f.set_actuator_force_torque(f64::NEG_INFINITY));
        assert!(!f.set_spring_modulation(Modulation::Constant(f64::NAN)));
        assert!(!f.set_damper_modulation(Modulation::SineStep {
            start: 1.,
            end: 1.,
            from: 0.,
            to: 1.
        }));
        assert_eq!(f, before);
        f.set_active(true);
        assert_eq!(f.force_torque(f64::NAN, 0., 0.), None);
        assert_eq!(f.force_torque(0., f64::INFINITY, 0.), None);
    }
}
