//! Pair composition following ChContactMaterialCompositionStrategy in
//! src/chrono/physics/ChContactMaterial.h.

use super::{nonnegative, Nsc};

/// Limits on direct contact torques in the rigid non-smooth solver.
/// Each pair uses the smaller length on the two bodies, independently
/// for rolling and spinning. Zero disables the corresponding resistance.
#[derive(Clone, Copy, Default, Debug, PartialEq)]
pub struct ContactResistance {
    /// Maximum rolling torque divided by normal force, in metres.
    pub rolling: f64,
    /// Maximum spinning torque divided by normal force, in metres.
    pub spinning: f64,
}

impl ContactResistance {
    /// Both lengths must be finite and nonnegative.
    pub fn valid(self) -> bool {
        nonnegative(self.rolling) && nonnegative(self.spinning)
    }

    pub(crate) fn combine(self, other: Self) -> Self {
        Self {
            rolling: self.rolling.min(other.rolling),
            spinning: self.spinning.min(other.spinning),
        }
    }
}

/// Non-smooth surface compliance. The two surfaces act in series.
/// Chrono stores and combines these values in single precision.
#[derive(Clone, Copy, Default, Debug, PartialEq)]
pub struct ContactCompliance {
    /// Normal displacement per unit force in m/N.
    pub normal: f64,
    /// Tangential displacement per unit force in m/N, active with normal compliance.
    pub tangential: f64,
    /// Rolling angle per unit torque in rad/(N m).
    pub rolling: f64,
    /// Spinning angle per unit torque in rad/(N m).
    pub spinning: f64,
    /// Time constant in seconds. The smaller of the two surfaces applies.
    pub damping: f64,
}

impl ContactCompliance {
    /// Reject negative values, overflow and positive values that would
    /// silently select a rigid contact after conversion to float.
    pub fn valid(self) -> bool {
        [
            self.normal,
            self.tangential,
            self.rolling,
            self.spinning,
            self.damping,
        ]
        .into_iter()
        .all(super::valid_nsc_coefficient)
    }

    pub(crate) fn combine(self, other: Self) -> Option<Self> {
        use super::contact_material::{CompositionStrategy, DefaultComposition};
        let sum =
            |a: f64, b: f64| f64::from(DefaultComposition.combine_compliance(a as f32, b as f32));
        let pair = Self {
            normal: sum(self.normal, other.normal),
            tangential: sum(self.tangential, other.tangential),
            rolling: sum(self.rolling, other.rolling),
            spinning: sum(self.spinning, other.spinning),
            damping: f64::from(
                DefaultComposition.combine_damping(self.damping as f32, other.damping as f32),
            ),
        };
        pair.valid().then_some(pair)
    }
}

/// Optional body contact coefficients. Each omitted field inherits the
/// corresponding system value before the two surfaces are combined.
#[derive(Clone, Copy, Default, Debug, PartialEq)]
pub struct Material {
    /// Coulomb friction coefficient for rigid contacts.
    pub friction: Option<f64>,
    /// Restitution for non-smooth impulses and Hertz damping.
    pub restitution: Option<f64>,
    /// Normal penalty stiffness in N/m.
    pub stiffness: Option<f64>,
    /// Normal penalty damping in N s/m.
    pub damping: Option<f64>,
}

impl Material {
    /// Coefficients must be finite and nonnegative. Restitution cannot exceed one.
    pub fn valid(self) -> bool {
        self.friction.is_none_or(nonnegative)
            && self.restitution.is_none_or(|e| (0.0..=1.0).contains(&e))
            && self.stiffness.is_none_or(nonnegative)
            && self.damping.is_none_or(nonnegative)
    }

    pub(crate) fn nsc(self, other: Self, default: Nsc) -> Nsc {
        Nsc {
            friction: self
                .friction
                .unwrap_or(default.friction)
                .min(other.friction.unwrap_or(default.friction)),
            restitution: self
                .restitution
                .unwrap_or(default.restitution)
                .min(other.restitution.unwrap_or(default.restitution)),
            ..default
        }
    }

    pub(crate) fn penalty(
        self,
        other: Self,
        friction: f64,
        stiffness: f64,
        damping: f64,
    ) -> (f64, f64, f64) {
        (
            self.friction
                .unwrap_or(friction)
                .min(other.friction.unwrap_or(friction)),
            self.stiffness
                .unwrap_or(stiffness)
                .midpoint(other.stiffness.unwrap_or(stiffness)),
            self.damping
                .unwrap_or(damping)
                .midpoint(other.damping.unwrap_or(damping)),
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn inherits_per_surface_before_combining() {
        let defaults = Nsc {
            friction: 0.4,
            restitution: 0.7,
            ..Nsc::default()
        };
        let a = Material {
            friction: Some(0.8),
            damping: Some(8.),
            ..Material::default()
        };
        let b = Material {
            restitution: Some(0.3),
            stiffness: Some(120.),
            ..Material::default()
        };
        assert_eq!(
            a.nsc(b, defaults),
            Nsc {
                restitution: 0.3,
                ..defaults
            }
        );
        assert_eq!(a.nsc(b, defaults), b.nsc(a, defaults));
        assert_eq!(a.penalty(b, 0.4, 80., 4.), (0.4, 100., 6.));
        assert_eq!(a.penalty(b, 0.4, 80., 4.), b.penalty(a, 0.4, 80., 4.));
    }

    #[test]
    fn explicit_values_replace_defaults_and_zero_is_distinct_from_missing() {
        let a = Material {
            friction: Some(1.1),
            restitution: Some(0.5),
            stiffness: Some(0.),
            damping: Some(0.),
        };
        let b = Material {
            friction: Some(0.9),
            restitution: Some(1.),
            stiffness: Some(80.),
            damping: Some(4.),
        };
        assert!(a.valid() && b.valid());
        let pair = a.nsc(b, Nsc::default());
        assert_eq!(pair.friction, 0.9);
        assert_eq!(pair.restitution, 0.5);
        assert_eq!(a.penalty(b, 0., 90., 5.), (0.9, 40., 2.));
    }

    #[test]
    fn averaging_preserves_extreme_finite_coefficients() {
        let m = Material::default();
        let tiny = f64::from_bits(1);
        assert!(m.valid());
        assert_eq!(m.nsc(m, Nsc::default()), Nsc::default());
        assert_eq!(m.penalty(m, 0., f64::MAX, tiny), (0., f64::MAX, tiny));
    }

    #[test]
    fn rejects_nonphysical_coefficients() {
        let d = Material::default();
        for value in [f64::NAN, f64::INFINITY, -0.01] {
            assert!(!Material {
                friction: Some(value),
                ..d
            }
            .valid());
            assert!(!Material {
                stiffness: Some(value),
                ..d
            }
            .valid());
            assert!(!Material {
                damping: Some(value),
                ..d
            }
            .valid());
            assert!(!Material {
                restitution: Some(value),
                ..d
            }
            .valid());
        }
        assert!(!Material {
            restitution: Some(1.01),
            ..d
        }
        .valid());
    }
}
