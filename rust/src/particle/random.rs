//! Seeded outlet distributions following ChRandomParticlePosition,
//! ChRandomParticleVelocity and ChRandomParticleAlignment. All samples are
//! local to the emitter. The default uses uniform sphere sampling. The
//! family-balancing mode follows Chrono on GCC/libstdc++, including its
//! right-to-left evaluation of vector and quaternion constructor arguments.

use crate::{
    math::{Quat, Vec3},
    sampling::SplitMix64,
};
use std::f64::consts::TAU;

/// Local random stream. Public construction selects SplitMix64. Cloning
/// preserves the current state, including a family emitter’s MT19937 stream.
#[derive(Clone, Debug)]
pub struct Rng {
    state: SplitMix64,
    chrono: Option<Box<crate::distribution::Random>>,
}

impl Rng {
    pub fn new(seed: u32) -> Self {
        Self {
            state: SplitMix64(u64::from(seed)),
            chrono: None,
        }
    }

    pub(super) fn chrono(seed: u32) -> Self {
        Self {
            state: SplitMix64(0),
            chrono: Some(Box::new(crate::distribution::Random::new(seed))),
        }
    }

    /// Uniform double in `[0, 1)`.
    pub fn uniform(&mut self) -> f64 {
        if let Some(rng) = &mut self.chrono {
            return rng.get();
        }
        self.state.unit()
    }

    fn speed(&mut self, min: f64, max: f64) -> Option<f64> {
        if !min.is_finite() || !max.is_finite() || min < 0. || max < min {
            return None;
        }
        Some(if min == max {
            min
        } else {
            min + self.uniform() * (max - min)
        })
    }
}

/// Centered outlets with positive full lengths. Disk specifies a radius.
/// Both flat outlets lie in the local XY plane.
#[derive(Clone, Copy, Debug)]
pub enum Position {
    Point,
    Rectangle { width: f64, height: f64 },
    Box(Vec3),
    Disk(f64),
}

impl Position {
    /// Uniform in area or volume. Invalid dimensions leave the stream unchanged.
    pub fn sample(self, rng: &mut Rng) -> Option<Vec3> {
        let valid = |x: f64| x.is_finite() && x > 0.;
        match self {
            Self::Point => Some(Vec3::ZERO),
            Self::Rectangle { width, height }
                if valid(width) && valid(height) && rng.chrono.is_some() =>
            {
                let y = height * rng.uniform() - 0.5 * height;
                let x = width * rng.uniform() - 0.5 * width;
                Some(Vec3::new(x, y, 0.))
            }
            Self::Rectangle { width, height } if valid(width) && valid(height) => Some(Vec3::new(
                width * (rng.uniform() - 0.5),
                height * (rng.uniform() - 0.5),
                0.,
            )),
            Self::Box(size) if valid(size.x) && valid(size.y) && valid(size.z) => Some(Vec3::new(
                size.x * (rng.uniform() - 0.5),
                size.y * (rng.uniform() - 0.5),
                size.z * (rng.uniform() - 0.5),
            )),
            Self::Disk(radius) if valid(radius) => {
                // The enclosed area grows quadratically with radius.
                let r = radius * rng.uniform().sqrt();
                let (sin, cos) = (TAU * rng.uniform()).sin_cos();
                Some(Vec3::new(r * cos, r * sin, 0.))
            }
            _ => None,
        }
    }
}

/// Linear or angular velocity with a constant vector or a uniformly
/// distributed speed between nonnegative bounds. Equal bounds fix the speed.
#[derive(Clone, Copy, Debug)]
pub enum Velocity {
    Constant(Vec3),
    Direction { direction: Vec3, min: f64, max: f64 },
    Isotropic { min: f64, max: f64 },
}

impl Velocity {
    pub fn sample(self, rng: &mut Rng) -> Option<Vec3> {
        match self {
            Self::Constant(v) => v.is_finite().then_some(v),
            Self::Direction {
                direction,
                min,
                max,
            } => {
                if !direction.is_finite() || direction.norm() < f64::MIN_POSITIVE {
                    return None;
                }
                Some(direction.normalized() * rng.speed(min, max)?)
            }
            Self::Isotropic { min, max } if rng.chrono.is_some() => {
                // ChRandomParticleVelocityAnyDirection normalizes a cube draw.
                let z = rng.uniform() - 0.5;
                let y = rng.uniform() - 0.5;
                let x = rng.uniform() - 0.5;
                Some(Vec3::new(x, y, z).normalized() * rng.speed(min, max)?)
            }
            Self::Isotropic { min, max } => {
                let speed = rng.speed(min, max)?;
                // Equal intervals of z cover equal areas on the unit sphere.
                let z = 2. * rng.uniform() - 1.;
                let radial = (1. - z * z).sqrt();
                let (sin, cos) = (TAU * rng.uniform()).sin_cos();
                Some(Vec3::new(radial * cos, radial * sin, z) * speed)
            }
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub enum Alignment {
    Fixed(Quat),
    Uniform,
}

impl Alignment {
    /// Return a unit quaternion. With `Rng::new`, uniform samples cover SO(3)
    /// with Haar measure. Family emitters use Chrono’s approximate alignment.
    pub fn sample(self, rng: &mut Rng) -> Option<Quat> {
        match self {
            Self::Fixed(q) => {
                (q.is_finite() && q.norm() >= f64::MIN_POSITIVE).then(|| q.normalized())
            }
            Self::Uniform if rng.chrono.is_some() => {
                // ChRandomParticleAlignmentUniform is approximate, unlike Haar.
                let mut draw = || 1. - 2. * rng.uniform();
                let (z, y, x, w) = (draw(), draw(), draw(), draw());
                Some(Quat::new(w, x, y, z).normalized())
            }
            Self::Uniform => {
                // Shoemake's construction samples the unit 3-sphere directly.
                let u = rng.uniform();
                let (a, b) = ((1. - u).sqrt(), u.sqrt());
                let (s1, c1) = (TAU * rng.uniform()).sin_cos();
                let (s2, c2) = (TAU * rng.uniform()).sin_cos();
                Some(Quat::new(b * c2, a * s1, a * c1, b * s2))
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn local_stream_is_the_shared_splitmix_of_the_samplers() {
        for seed in [0, 7, u32::MAX] {
            let mut rng = Rng::new(seed);
            let mut shared = SplitMix64(u64::from(seed));
            for _ in 0..16 {
                assert_eq!(rng.uniform(), shared.unit());
            }
        }
    }

    #[test]
    fn splitmix_sequence_and_replay() {
        let mut rng = Rng::new(0);
        assert_eq!(rng.uniform(), 0.8833108082136426);
        let mut copy = rng.clone();
        for _ in 0..100 {
            let u = rng.uniform();
            assert!((0.0..1.0).contains(&u));
            assert_eq!(u, copy.uniform());
        }
    }

    #[test]
    fn constants_and_invalid_parameters_do_not_consume_randomness() {
        let mut rng = Rng::new(31);
        assert_eq!(Position::Point.sample(&mut rng), Some(Vec3::ZERO));
        assert_eq!(Velocity::Constant(Vec3::X).sample(&mut rng), Some(Vec3::X));
        assert_eq!(
            Velocity::Direction {
                direction: 4. * Vec3::Y,
                min: 2.,
                max: 2.
            }
            .sample(&mut rng),
            Some(2. * Vec3::Y)
        );
        assert_eq!(
            Alignment::Fixed(Quat::new(2., 0., 0., 0.)).sample(&mut rng),
            Some(Quat::IDENTITY)
        );
        assert!(Position::Disk(-1.).sample(&mut rng).is_none());
        assert!(Position::Box(Vec3::X).sample(&mut rng).is_none());
        assert!(Position::Rectangle {
            width: 1.,
            height: f64::NAN
        }
        .sample(&mut rng)
        .is_none());
        assert!(Velocity::Direction {
            direction: Vec3::ZERO,
            min: 0.,
            max: 1.
        }
        .sample(&mut rng)
        .is_none());
        assert!(Velocity::Isotropic { min: 2., max: 1. }
            .sample(&mut rng)
            .is_none());
        assert!(Alignment::Fixed(Quat::new(0., 0., 0., 0.))
            .sample(&mut rng)
            .is_none());
        assert_eq!(rng.uniform(), Rng::new(31).uniform());
    }

    #[test]
    fn outlet_dimensions_and_disk_area() {
        let mut rng = Rng::new(23);
        let rectangle = Position::Rectangle {
            width: 2.,
            height: 4.,
        };
        let volume = Position::Box(Vec3::new(2., 4., 6.));
        let mut r2 = 0.;
        for _ in 0..10000 {
            let p = rectangle.sample(&mut rng).unwrap();
            assert!(p.x.abs() <= 1. && p.y.abs() <= 2. && p.z == 0.);
            let p = volume.sample(&mut rng).unwrap();
            assert!(p.x.abs() <= 1. && p.y.abs() <= 2. && p.z.abs() <= 3.);
            let p = Position::Disk(2.).sample(&mut rng).unwrap();
            assert!(p.norm_squared() <= 4. && p.z == 0.);
            r2 += p.norm_squared();
        }
        assert!((r2 / 10000. - 2.).abs() < 0.04);
    }

    #[test]
    fn isotropic_velocity_and_uniform_orientation() {
        let mut rng = Rng::new(99);
        let mut mean_speed = 0.;
        let mut moments = [(0., 0.); 2];
        for _ in 0..20000 {
            let v = Velocity::Isotropic { min: 1., max: 3. }
                .sample(&mut rng)
                .unwrap();
            assert!((1.0..=3.0).contains(&v.norm()));
            mean_speed += v.norm();
            let q = Alignment::Uniform.sample(&mut rng).unwrap();
            assert!((q.norm() - 1.).abs() < 1e-12);
            for ((first, fourth), z) in moments
                .iter_mut()
                .zip([v.normalized().z, q.rotate(Vec3::Z).z])
            {
                *first += z;
                *fourth += z.powi(4);
            }
        }
        assert!((mean_speed / 20000. - 2.).abs() < 0.02);
        for (first, fourth) in moments {
            assert!((first / 20000.).abs() < 0.02);
            assert!((fourth / 20000. - 0.2).abs() < 0.01);
        }
    }
}
