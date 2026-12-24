//! Seeded spherical and intensity noise following ChFilterLidarNoiseXYZI.
use super::{ray, Vec3};
use crate::noise::Generator;

/// Independent Gaussian standard deviations for one LiDAR return.
/// Angles are in radians, range in metres. The default leaves returns intact.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Noise {
    pub range: f64,
    pub horizontal: f64,
    pub vertical: f64,
    pub intensity: f64,
}

impl Noise {
    pub(crate) fn valid(self) -> bool {
        [self.range, self.horizontal, self.vertical, self.intensity]
            .iter()
            .all(|&s| s.is_finite() && s >= 0.)
    }

    pub(crate) fn apply(
        self,
        position: Vec3,
        intensity: f64,
        seed: &mut u32,
    ) -> Option<(Vec3, f64)> {
        if !self.valid() || !position.is_finite() || !intensity.is_finite() {
            return None;
        }
        if self == Self::default() || intensity <= 0. {
            return Some((position, intensity));
        }
        let xy = crate::math::hypot(position.x, position.y);
        let range = crate::math::hypot(xy, position.z);
        if !range.is_finite() {
            return None;
        }
        if range <= 1e-7 {
            return Some((position, intensity));
        }

        // Consume exactly four draws per eligible return, including channels
        // whose standard deviation is zero. Commit only after validation.
        let mut rng = Generator(*seed);
        let range = range + self.range * rng.gaussian();
        let horizontal = self.horizontal * rng.gaussian();
        let vertical = self.vertical * rng.gaussian();
        let intensity = intensity + self.intensity * rng.gaussian();
        if ![range, horizontal, vertical, intensity]
            .iter()
            .all(|v| v.is_finite())
        {
            return None;
        }
        let position = if self.range == 0. && self.horizontal == 0. && self.vertical == 0. {
            position
        } else {
            let azimuth = position.y.atan2(position.x) + horizontal;
            let elevation = position.z.atan2(xy) + vertical;
            ray(azimuth, elevation) * range.max(0.)
        };
        if !position.is_finite() {
            return None;
        }
        *seed = rng.0;
        Some((position, intensity.max(0.)))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn seeded_spherical_offsets_follow_channel_order() {
        let noise = Noise {
            range: 0.5,
            horizontal: 0.1,
            vertical: 0.2,
            intensity: 0.3,
        };
        let mut seed = 42;
        let (p, intensity) = noise.apply(Vec3::new(3., 4., 12.), 0.5, &mut seed).unwrap();
        assert_eq!(seed, 1_538_354_858);
        assert!((p.norm() - (13. - 0.5 * 3.3634208030192707)).abs() < 1e-13);
        let azimuth = 4_f64.atan2(3.) - 0.1 * 1.5605735521211155;
        let elevation = 12_f64.atan2(5.) + 0.2 * 0.9015714962987873;
        assert!((p.y.atan2(p.x) - azimuth).abs() < 1e-13);
        assert!((p.z.atan2(crate::math::hypot(p.x, p.y)) - elevation).abs() < 1e-13);
        assert!((intensity - (0.5 - 0.3 * 0.20207126942264278)).abs() < 1e-13);
    }

    #[test]
    fn skips_and_intensity_only_preserve_coordinates() {
        let noise = Noise {
            intensity: 1.,
            ..Noise::default()
        };
        let mut seed = 1;
        let p = Vec3::new(2., -3., 7.);
        for (law, point, i) in [
            (Noise::default(), p, 1.),
            (noise, p, 0.),
            (noise, Vec3::X * 1e-7, 1.),
        ] {
            assert_eq!(law.apply(point, i, &mut seed), Some((point, i)));
            assert_eq!(seed, 1);
        }
        assert_eq!(noise.apply(p, 0.5, &mut seed), Some((p, 0.)));
        assert_eq!(seed, 854_716_505);
    }

    #[test]
    fn clamp_finite_negative_range_and_roll_back_invalid_draws() {
        let mut seed = 42;
        for range in [-1., f64::NAN, f64::INFINITY, f64::MAX] {
            let noise = Noise {
                range,
                ..Noise::default()
            };
            assert!(noise.apply(Vec3::X, 0.5, &mut seed).is_none());
            assert_eq!(seed, 42);
        }
        let noise = Noise {
            range: 1.,
            ..Noise::default()
        };
        assert_eq!(
            noise.apply(Vec3::X, 0.5, &mut seed),
            Some((Vec3::ZERO, 0.5))
        );
        assert_eq!(seed, 1_538_354_858);
    }
}
