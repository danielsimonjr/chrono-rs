//! Ratio and reaction conventions of ChShaftsPlanetary.
use super::{valid_planetary, Link};

impl Link {
    /// Specify the ordinary (carrier locked) speed ratio of C to B.
    /// With A as carrier the relation is ω_C − ω_A = t (ω_B − ω_A).
    pub fn planetary_ordinary(a: usize, b: usize, c: usize, t: f64) -> Option<Self> {
        let ratios = [1. - t, t, -1.];
        valid_planetary(a, b, c, ratios, usize::MAX).then_some(Self::Planetary { a, b, c, ratios })
    }

    /// The three shafts and the ratios of a planetary row, with or without phase recovery, enabled or not. None for
    /// another link.
    pub fn planetary_parts(self) -> Option<([usize; 3], [f64; 3])> {
        match self {
            Self::Planetary { a, b, c, ratios } => Some(([a, b, c], ratios)),
            Self::PhasedPlanetary(p) => Some((p.shafts, p.ratios)),
            _ => None,
        }
    }

    /// Map the multiplier returned by [super::step] to torques applied to
    /// shafts A, B and C, in that order. Returns None for other link types,
    /// invalid coefficients or nonfinite torques.
    pub fn planetary_torques(self, reaction: f64) -> Option<[f64; 3]> {
        let ([a, b, c], ratios) = self.planetary_parts()?;
        if !valid_planetary(a, b, c, ratios, usize::MAX) || !reaction.is_finite() {
            return None;
        }
        let torques = ratios.map(|r| r * reaction);
        torques.iter().all(|v| v.is_finite()).then_some(torques)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::shaft::{step, Shaft};

    #[test]
    fn ordinary_ratio_includes_zero_and_unit_transmission() {
        for (t, expected) in [
            (-2., [9., -6., -3.]),
            (0., [3., 0., -3.]),
            (1., [0., 3., -3.]),
            (0.5, [1.5, 1.5, -3.]),
        ] {
            let link = Link::planetary_ordinary(2, 0, 1, t).unwrap();
            assert_eq!(link.planetary_torques(3.), Some(expected));
        }
    }

    #[test]
    fn rescaling_constraint_preserves_speeds_and_individual_torques() {
        let initial = [(3., 4.), (2., -1.), (1., 2.)].map(|(inertia, speed)| Shaft {
            inertia,
            speed,
            angle: 0.,
            torque: 0.,
            fixed: false,
        });
        // Initial slip is 12 and inverse effective inertia is 6. The
        // unscaled impulse is -2 N·m·s, or -16 N·m over the step.
        for scale in [1., 1e-150, 1e150, -1e-150, -1e150] {
            let mut shafts = initial;
            let link = Link::Planetary {
                a: 0,
                b: 1,
                c: 2,
                ratios: [3., -2., -1.].map(|r| scale * r),
            };
            let multiplier = step(&mut shafts, &[link], 0.125).unwrap()[0];
            assert!((multiplier * scale + 16.).abs() < 1e-9);
            let torques = link.planetary_torques(multiplier).unwrap();
            for i in 0..3 {
                assert!((shafts[i].speed - [2., 1., 4.][i]).abs() < 1e-10);
                assert!((torques[i] - [-48., 32., 16.][i]).abs() < 1e-9);
            }
        }
    }

    #[test]
    fn invalid_link_or_overflow_has_no_torque_triplet() {
        assert!(Link::planetary_ordinary(0, 1, 0, 1.).is_none());
        assert!(Link::planetary_ordinary(0, 1, usize::MAX, 1.).is_none());
        assert!(Link::planetary_ordinary(0, 1, 2, f64::NAN).is_none());
        let link = Link::planetary_ordinary(0, 1, 2, -2.).unwrap();
        assert!(link.planetary_torques(f64::MAX).is_none());
        assert!(link.planetary_torques(f64::INFINITY).is_none());
        let gear = Link::Gear {
            a: 0,
            b: 1,
            ratio: 1.,
        };
        assert!(gear.planetary_torques(1.).is_none());
        let invalid = Link::Planetary {
            a: 0,
            b: 1,
            c: 2,
            ratios: [1., 0., 0.],
        };
        assert!(invalid.planetary_torques(1.).is_none());
    }
}
