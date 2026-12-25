//! Travel limit of one link coordinate: bounds, cushion forces and violation,
//! following `src/chrono/physics/ChLinkLimit.cpp`. Coordinates are in m or
//! rad, rates in m/s or rad/s, stiffness in N/m (or N m/rad), damping in
//! N s/m (or N m s/rad). The unilateral constraint rows themselves are owned
//! by the guide joint; see `Joint::LimitedPrismatic`. This type holds the
//! bounds, the penalty (cushion) law and the activation flags.
//!
//! Setters keep the ordering rules of the C++ class: lowering the maximum
//! below the minimum drags the minimum down, and an overlap of the cushions is
//! trimmed from the cushion that was not just set. Replaying the same setter
//! calls in the same order therefore gives identical state.

use super::force::valid_modulation;
use crate::loads::Modulation;

const NO_LIMIT: f64 = 999_999_999.;
const THIN_CUSHION: f64 = 0.000_000_1;

/// Hard stops and cushion forces of one coordinate (ChLinkLimit).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LinkLimit {
    active: bool,
    penalty_only: bool,
    max: f64,
    min: f64,
    max_cushion: f64,
    min_cushion: f64,
    stiffness_max: f64,
    stiffness_min: f64,
    damping_max: f64,
    damping_min: f64,
    stiffness_max_modulation: Modulation,
    stiffness_min_modulation: Modulation,
    damping_max_modulation: Modulation,
    damping_min_modulation: Modulation,
    polar_max: Modulation,
    lower_constraint: bool,
    upper_constraint: bool,
}

impl Default for LinkLimit {
    /// Inactive limit on [-1, 1] without cushions, K = 1000 and R = 100. Both
    /// unilateral rows start disabled; `set_max` and `set_min` enable them.
    fn default() -> Self {
        Self {
            active: false,
            penalty_only: false,
            max: 1.,
            min: -1.,
            max_cushion: 0.,
            min_cushion: 0.,
            stiffness_max: 1000.,
            stiffness_min: 1000.,
            damping_max: 100.,
            damping_min: 100.,
            stiffness_max_modulation: Modulation::Constant(1.),
            stiffness_min_modulation: Modulation::Constant(1.),
            damping_max_modulation: Modulation::Constant(1.),
            damping_min_modulation: Modulation::Constant(1.),
            polar_max: Modulation::Constant(1.),
            lower_constraint: false,
            upper_constraint: false,
        }
    }
}

macro_rules! scalar {
    ($get:ident, $set:ident, $field:ident, $name:literal) => {
        #[doc = concat!("ChLinkLimit::Get", $name, ".")]
        pub fn $get(&self) -> f64 {
            self.$field
        }

        #[doc = concat!("ChLinkLimit::Set", $name, ". A non-finite value is rejected.")]
        pub fn $set(&mut self, value: f64) -> bool {
            value.is_finite() && {
                self.$field = value;
                true
            }
        }
    };
}

macro_rules! function {
    ($get:ident, $set:ident, $field:ident, $name:literal) => {
        #[doc = concat!("ChLinkLimit::Get", $name, ".")]
        pub fn $get(&self) -> Modulation {
            self.$field
        }

        #[doc = concat!("ChLinkLimit::Set", $name, ". An invalid function is rejected.")]
        pub fn $set(&mut self, value: Modulation) -> bool {
            valid_modulation(value) && {
                self.$field = value;
                true
            }
        }
    };
}

impl LinkLimit {
    /// ChLinkLimit::ChLinkLimit.
    pub fn new() -> Self {
        Self::default()
    }

    /// ChLinkLimit::IsActive.
    pub fn is_active(&self) -> bool {
        self.active
    }

    /// ChLinkLimit::SetActive.
    pub fn set_active(&mut self, active: bool) {
        self.active = active;
    }

    /// True when only the cushion law acts and no hard stop is imposed (ChLinkLimit::IsPenalty).
    pub fn is_penalty(&self) -> bool {
        self.penalty_only
    }

    /// ChLinkLimit::SetPenalty.
    pub fn set_penalty(&mut self, penalty_only: bool) {
        self.penalty_only = penalty_only;
    }

    /// Unilateral row of the lower stop (`constr_lower.IsActive`).
    pub fn lower_constraint_active(&self) -> bool {
        self.lower_constraint
    }

    /// Unilateral row of the upper stop (`constr_upper.IsActive`).
    pub fn upper_constraint_active(&self) -> bool {
        self.upper_constraint
    }

    /// `constr_lower.SetActive`.
    pub fn set_lower_constraint_active(&mut self, active: bool) {
        self.lower_constraint = active;
    }

    /// `constr_upper.SetActive`.
    pub fn set_upper_constraint_active(&mut self, active: bool) {
        self.upper_constraint = active;
    }

    /// Upper bound (ChLinkLimit::GetMax).
    pub fn max(&self) -> f64 {
        self.max
    }

    /// Lower bound (ChLinkLimit::GetMin).
    pub fn min(&self) -> f64 {
        self.min
    }

    /// Thickness of the upper cushion (ChLinkLimit::GetMaxCushion).
    pub fn max_cushion(&self) -> f64 {
        self.max_cushion
    }

    /// Thickness of the lower cushion (ChLinkLimit::GetMinCushion).
    pub fn min_cushion(&self) -> f64 {
        self.min_cushion
    }
    scalar!(
        spring_coefficient_max,
        set_spring_coefficient_max,
        stiffness_max,
        "SpringCoefficientMax"
    );
    scalar!(
        spring_coefficient_min,
        set_spring_coefficient_min,
        stiffness_min,
        "SpringCoefficientMin"
    );
    scalar!(
        damping_coefficient_max,
        set_damping_coefficient_max,
        damping_max,
        "DampingCoefficientMax"
    );
    scalar!(
        damping_coefficient_min,
        set_damping_coefficient_min,
        damping_min,
        "DampingCoefficientMin"
    );
    function!(
        spring_modulation_max,
        set_spring_modulation_max,
        stiffness_max_modulation,
        "SpringModulationMax"
    );
    function!(
        spring_modulation_min,
        set_spring_modulation_min,
        stiffness_min_modulation,
        "SpringModulationMin"
    );
    function!(
        damper_modulation_max,
        set_damper_modulation_max,
        damping_max_modulation,
        "DamperModulationMax"
    );
    function!(
        damper_modulation_min,
        set_damper_modulation_min,
        damping_min_modulation,
        "DamperModulationMin"
    );
    function!(
        polar_angle_modulation_max,
        set_polar_angle_modulation_max,
        polar_max,
        "PolarAngleModulationMax"
    );

    /// ChLinkLimit::SetMax. Enables the upper unilateral row and trims the
    /// minimum and the cushions to stay consistent. A non-finite value is rejected.
    pub fn set_max(&mut self, value: f64) -> bool {
        if !value.is_finite() {
            return false;
        }
        self.max = value;
        if self.max < self.min {
            self.min = self.max;
        }
        if self.max - self.max_cushion < self.min {
            self.max_cushion = self.max - self.min;
        }
        if self.max - self.max_cushion < self.min + self.min_cushion {
            self.min_cushion = self.max - self.min - self.max_cushion;
        }
        self.upper_constraint = true;
        true
    }

    /// ChLinkLimit::SetMin. Enables the lower unilateral row and trims the
    /// maximum and the cushions to stay consistent. A non-finite value is rejected.
    pub fn set_min(&mut self, value: f64) -> bool {
        if !value.is_finite() {
            return false;
        }
        self.min = value;
        if self.min > self.max {
            self.max = self.min;
        }
        if self.min + self.min_cushion > self.max {
            self.min_cushion = self.max - self.min;
        }
        if self.min + self.min_cushion > self.max - self.max_cushion {
            self.max_cushion = self.max - self.min - self.min_cushion;
        }
        self.lower_constraint = true;
        true
    }

    /// ChLinkLimit::SetMaxCushion. A non-finite value is rejected.
    pub fn set_max_cushion(&mut self, value: f64) -> bool {
        if !value.is_finite() {
            return false;
        }
        self.max_cushion = value;
        if self.max - self.max_cushion < self.min {
            self.max_cushion = self.max - self.min;
        }
        if self.max - self.max_cushion < self.min + self.min_cushion {
            self.min_cushion = self.max - self.min - self.max_cushion;
        }
        true
    }

    /// ChLinkLimit::SetMinCushion. A non-finite value is rejected.
    pub fn set_min_cushion(&mut self, value: f64) -> bool {
        if !value.is_finite() {
            return false;
        }
        self.min_cushion = value;
        if self.min + self.min_cushion > self.max {
            self.min_cushion = self.max - self.min;
        }
        if self.min + self.min_cushion > self.max - self.max_cushion {
            self.max_cushion = self.max - self.min - self.min_cushion;
        }
        true
    }

    /// Polar half-angle at the polar angle `polar` in rad (ChLinkLimit::GetPolarAngleMax).
    pub fn polar_angle_max(&self, polar: f64) -> Option<f64> {
        self.polar_max.value(polar)
    }

    /// Signed distance beyond a hard stop, zero inside the range, at a penalty
    /// limit or when inactive (ChLinkLimit::GetViolation).
    pub fn violation(&self, x: f64) -> Option<f64> {
        if !x.is_finite() {
            return None;
        }
        if !self.active || self.penalty_only || (x > self.min && x < self.max) {
            return Some(0.);
        }
        Some(if x <= self.min {
            x - self.min
        } else {
            x - self.max
        })
    }

    /// Cushion force or torque on a coordinate `x` moving at `x_dt`
    /// (ChLinkLimit::GetForceTorque). Like the C++ method, it does not test
    /// the active flag; callers apply it only while the limit is active. The
    /// result pushes the coordinate back into range and never pulls.
    pub fn force_torque(&self, x: f64, x_dt: f64) -> Option<f64> {
        if !x.is_finite() || !x_dt.is_finite() {
            return None;
        }
        let (min_val, max_val) = if self.penalty_only {
            (-NO_LIMIT, NO_LIMIT)
        } else {
            (self.min, self.max)
        };
        if x > min_val && x < self.min + self.min_cushion {
            let depth = (self.min + self.min_cushion) - x;
            let normalized = if self.min_cushion >= THIN_CUSHION {
                depth / self.min_cushion
            } else {
                1.
            }
            .min(1.);
            let mut force =
                depth * self.stiffness_min * self.stiffness_min_modulation.value(normalized)?;
            force += (-x_dt) * self.damping_min * self.damping_min_modulation.value(normalized)?;
            return finite(force.max(0.));
        }
        if x < max_val && x > self.max - self.max_cushion {
            let depth = x - (self.max - self.max_cushion);
            let normalized = if self.max_cushion >= THIN_CUSHION {
                depth / self.max_cushion
            } else {
                1.
            }
            .min(1.);
            let mut force =
                (-depth) * self.stiffness_max * self.stiffness_max_modulation.value(normalized)?;
            force += (-x_dt) * self.damping_max * self.damping_max_modulation.value(normalized)?;
            return finite(force.min(0.));
        }
        Some(0.)
    }

    /// Cushion torque of a conical limit at polar angle `polar` in rad
    /// (ChLinkLimit::GetPolarForce). `x` is the zenith angle and `x_dt` its rate.
    pub fn polar_force(&self, x: f64, x_dt: f64, polar: f64) -> Option<f64> {
        if ![x, x_dt, polar].iter().all(|v| v.is_finite()) {
            return None;
        }
        let max_val = if self.penalty_only {
            NO_LIMIT
        } else {
            self.max
        };
        let angle_max = self.polar_max.value(polar)?;
        if x < max_val && x > angle_max - self.max_cushion {
            let thickness = self.max_cushion.min(angle_max);
            let depth = x - (angle_max - self.max_cushion);
            let normalized = if thickness >= THIN_CUSHION {
                depth / thickness
            } else {
                1.
            }
            .min(1.);
            let mut force =
                (-depth) * self.stiffness_max * self.stiffness_max_modulation.value(normalized)?;
            force += (-x_dt) * self.damping_max * self.damping_max_modulation.value(normalized)?;
            return finite(force.min(0.));
        }
        Some(0.)
    }
}

fn finite(value: f64) -> Option<f64> {
    value.is_finite().then_some(value)
}

impl LinkLimit {
    pub(crate) fn write(&self, w: &mut crate::archive::Writer) -> Option<()> {
        for flag in [
            self.active,
            self.penalty_only,
            self.lower_constraint,
            self.upper_constraint,
        ] {
            w.bool(flag)?;
        }
        for value in [
            self.min,
            self.max,
            self.min_cushion,
            self.max_cushion,
            self.stiffness_max,
            self.stiffness_min,
            self.damping_max,
            self.damping_min,
        ] {
            w.f64(value)?;
        }
        for modulation in [
            self.stiffness_max_modulation,
            self.stiffness_min_modulation,
            self.damping_max_modulation,
            self.damping_min_modulation,
            self.polar_max,
        ] {
            modulation.write(w)?;
        }
        Some(())
    }

    /// Restore the stored state directly. The setters would trim values that
    /// a caller had set in a different order.
    pub(crate) fn read(r: &mut crate::archive::Reader<'_>) -> Option<Self> {
        let mut limit = Self::new();
        limit.active = r.bool()?;
        limit.penalty_only = r.bool()?;
        limit.lower_constraint = r.bool()?;
        limit.upper_constraint = r.bool()?;
        limit.min = r.f64()?;
        limit.max = r.f64()?;
        limit.min_cushion = r.f64()?;
        limit.max_cushion = r.f64()?;
        limit.stiffness_max = r.f64()?;
        limit.stiffness_min = r.f64()?;
        limit.damping_max = r.f64()?;
        limit.damping_min = r.f64()?;
        limit.stiffness_max_modulation = Modulation::read(r)?;
        limit.stiffness_min_modulation = Modulation::read(r)?;
        limit.damping_max_modulation = Modulation::read(r)?;
        limit.damping_min_modulation = Modulation::read(r)?;
        limit.polar_max = Modulation::read(r)?;
        let scalars = [
            limit.min,
            limit.max,
            limit.min_cushion,
            limit.max_cushion,
            limit.stiffness_max,
            limit.stiffness_min,
            limit.damping_max,
            limit.damping_min,
        ];
        let modulations = [
            limit.stiffness_max_modulation,
            limit.stiffness_min_modulation,
            limit.damping_max_modulation,
            limit.damping_min_modulation,
            limit.polar_max,
        ];
        (scalars.iter().all(|v| v.is_finite())
            && limit.min <= limit.max
            && modulations.into_iter().all(valid_modulation))
        .then_some(limit)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn write_and_read_round_trip_every_setting() {
        // ChLinkLimit::ArchiveOut and ArchiveIn: the flags, the bounds, the cushions, the coefficients and the modulations.
        let mut f = LinkLimit::new();
        f.set_active(true);
        f.set_penalty(true);
        assert!(f.set_max(2.));
        assert!(f.set_min(-1.));
        assert!(f.set_max_cushion(0.5));
        assert!(f.set_spring_coefficient_min(40.));
        assert!(f.set_polar_angle_modulation_max(Modulation::Sine {
            amplitude: 0.5,
            frequency_hz: 2.,
            phase: 0.1,
            shift: 1.
        }));
        let mut w = crate::archive::Writer::new(*b"LLIM");
        f.write(&mut w).unwrap();
        let bytes = w.finish();
        let mut r = crate::archive::Reader::new(&bytes, *b"LLIM").unwrap();
        assert_eq!(LinkLimit::read(&mut r), Some(f));
        assert!(r.done());
        // A truncated record reads as nothing.
        let mut short = crate::archive::Reader::new(&bytes[..bytes.len() - 8], *b"LLIM");
        assert!(short.as_mut().and_then(LinkLimit::read).is_none());
    }

    #[test]
    fn setters_trim_bounds_and_cushions_in_call_order() {
        let mut l = LinkLimit::new();
        assert!(l.set_max_cushion(5.));
        assert_eq!(l.max_cushion(), 2.);
        assert!(l.set_min_cushion(1.));
        assert_eq!((l.min_cushion(), l.max_cushion()), (1., 1.));
        assert!(l.set_max(-3.));
        assert_eq!(
            (l.min(), l.max(), l.min_cushion(), l.max_cushion()),
            (-3., -3., 0., 0.)
        );
        assert!(l.set_min(4.));
        assert_eq!((l.min(), l.max()), (4., 4.));
    }

    #[test]
    fn cushion_pushes_back_and_never_pulls() {
        let mut l = LinkLimit::new();
        l.set_active(true);
        assert!(l.set_max_cushion(0.5));
        assert!(l.set_min_cushion(0.5));
        // Inside the upper cushion, moving outward: stiffness plus damping.
        assert_eq!(l.force_torque(0.75, 1.), Some(-250. - 100.));
        // Moving away fast would pull; the force clips to zero.
        assert_eq!(l.force_torque(0.75, -10.), Some(0.));
        assert_eq!(l.force_torque(-0.75, 0.), Some(250.));
        assert_eq!(l.force_torque(0., 0.), Some(0.));
        assert!(!l.is_penalty());
        assert_eq!(l.violation(1.5), Some(0.5));
        assert_eq!(l.violation(-2.), Some(-1.));
        l.set_penalty(true);
        assert_eq!(l.violation(1.5), Some(0.));
        assert_eq!(l.force_torque(f64::NAN, 0.), None);
    }

    #[test]
    fn invalid_input_is_rejected_with_state_unchanged() {
        let mut l = LinkLimit::new();
        let before = l;
        assert!(!l.set_max(f64::NAN));
        assert!(!l.set_min(f64::INFINITY));
        assert!(!l.set_max_cushion(f64::NAN));
        assert!(!l.set_spring_coefficient_max(f64::NAN));
        assert!(!l.set_damper_modulation_min(Modulation::Constant(f64::NAN)));
        assert_eq!(l, before);
    }
}
