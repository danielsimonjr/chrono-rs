//! Rigid particle generators based on ChRandomShapeCreatorFromFamilies.
//! Independent weighted draws or an adaptive count or mass mixture.

use super::random::Rng;
use crate::geometry::{Capsule, Cuboid, Cylinder, Sphere};
use crate::math::Vec3;
use crate::physics::Body;

/// Unscaled dimensions in metres.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Shape {
    /// Radius.
    Sphere(f64),
    /// Straight length excludes the two caps.
    Capsule { radius: f64, height: f64 },
    /// Full height between flat ends along the local Z axis.
    Cylinder { radius: f64, height: f64 },
    /// Full local side lengths.
    Box(Vec3),
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Family {
    pub shape: Shape,
    /// Homogeneous material density in kg/m³.
    pub density: f64,
    /// Relative weight. Zero disables a family in independent draws.
    /// Balanced mixtures require positive weights.
    pub weight: f64,
    /// Positive lower bound for the uniform scale.
    pub min_scale: f64,
    /// Upper bound. Set equal to min_scale for a constant size.
    pub max_scale: f64,
}

impl Family {
    fn body(&self, scale: f64) -> Option<Body> {
        match self.shape {
            Shape::Sphere(radius) => {
                let shape = Sphere::new(radius * scale)?;
                let mass = shape.volume() * self.density;
                let mut body = Body::new(mass, Vec3::ZERO).ok()?;
                body.radius = shape.radius();
                body.inertia = shape.gyration() * mass;
                // All three principal moments of the solid sphere are equal.
                (body.inertia.is_finite() && body.inertia.x > 0.0).then_some(body)
            }
            Shape::Capsule { radius, height } => {
                let shape = Capsule::new(radius * scale, height * scale)?;
                Body::capsule(
                    shape.volume() * self.density,
                    Vec3::ZERO,
                    shape.radius(),
                    shape.height(),
                )
                .ok()
            }
            Shape::Cylinder { radius, height } => {
                let shape = Cylinder::new(radius * scale, height * scale)?;
                Body::cylinder(
                    shape.volume() * self.density,
                    Vec3::ZERO,
                    shape.radius(),
                    shape.height(),
                )
                .ok()
            }
            Shape::Box(lengths) => {
                let shape = Cuboid::new(lengths * scale)?;
                Body::cuboid(shape.volume() * self.density, Vec3::ZERO, shape.lengths()).ok()
            }
        }
    }
}

/// Quantity used by ChRandomShapeCreatorFromFamilies to track the mix.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FamilyMode {
    Count,
    Mass,
}

#[derive(Clone, Debug)]
pub(super) struct Balance {
    mode: FamilyMode,
    targets: Vec<f64>,
    emitted: Vec<f64>,
}

impl Balance {
    pub(super) fn new(families: &[Family], mode: FamilyMode) -> Option<Self> {
        validate(families)?;
        let sum: f64 = families.iter().map(|f| f.weight).sum();
        let scale = 1. / sum;
        let targets: Vec<_> = families.iter().map(|f| f.weight * scale).collect();
        // Chrono falls back to the starting index on exact ties, so even a
        // zero-weight creator could win. Require only active families here.
        if targets.iter().any(|&p| !p.is_finite() || p <= 0.) {
            return None;
        }
        Some(Self {
            mode,
            targets,
            emitted: vec![0.; families.len()],
        })
    }

    pub(super) fn sample(&mut self, families: &[Family], rng: &mut Rng) -> Option<(usize, Body)> {
        let total: f64 = self.emitted.iter().sum();
        if !total.is_finite() {
            return None;
        }
        // Chrono multiplies the draw by n-1, so the scan never starts
        // on the last of multiple families. Exact ties make a full loop.
        let n = families.len();
        let start = ((n - 1) as f64 * rng.uniform()) as usize;
        let index = (start..n)
            .chain(0..start)
            .find(|&i| total == 0. || self.emitted[i] / total < self.targets[i])
            .unwrap_or(start);
        let f = &families[index];
        // ChConstantDistribution consumes no random word.
        let scale = if f.min_scale == f.max_scale {
            f.min_scale
        } else {
            f.min_scale + rng.uniform() * (f.max_scale - f.min_scale)
        };
        let body = f.body(scale.min(f.max_scale))?;
        self.emitted[index] += match self.mode {
            FamilyMode::Count => 1.,
            FamilyMode::Mass => body.mass(),
        };
        self.emitted[index].is_finite().then_some((index, body))
    }
}

fn validate(families: &[Family]) -> Option<f64> {
    let mut largest = 0.0_f64;
    for f in families {
        if !f.weight.is_finite()
            || f.weight < 0.0
            || !f.min_scale.is_finite()
            || f.min_scale <= 0.0
            || !f.max_scale.is_finite()
            || f.max_scale < f.min_scale
        {
            return None;
        }
        // Mass and principal inertia increase monotonically with scale.
        f.body(f.min_scale)?;
        if f.max_scale != f.min_scale {
            f.body(f.max_scale)?;
        }
        largest = largest.max(f.weight);
    }
    if largest == 0.0 {
        return None;
    }
    Some(largest)
}

/// Generate a stationary, collision-enabled solid at the origin. Draw the
/// family first, then apply one scale factor to all its dimensions. Every
/// successful sample consumes exactly two uniform draws.
///
/// Empty mixtures, all-zero weights, invalid families and unrepresentable
/// mass or inertia at either scale bound are rejected before drawing.
pub fn sample(families: &[Family], rng: &mut Rng) -> Option<Body> {
    Some(sample_indexed(families, rng)?.1)
}

pub(super) fn sample_indexed(families: &[Family], rng: &mut Rng) -> Option<(usize, Body)> {
    let largest = validate(families)?;
    // Scaling by the largest weight prevents overflow when summing.
    let total: f64 = families.iter().map(|f| f.weight / largest).sum();
    let target = rng.uniform() * total;
    let mut cumulative = 0.0;
    let mut selected = None;
    for (i, family) in families.iter().enumerate().filter(|(_, f)| f.weight > 0.0) {
        selected = Some((i, family));
        cumulative += family.weight / largest;
        if target < cumulative {
            break;
        }
    }
    let (i, family) = selected?;
    let scale = family.min_scale + rng.uniform() * (family.max_scale - family.min_scale);
    Some((i, family.body(scale.min(family.max_scale))?))
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::PI;

    const BALL: Family = Family {
        shape: Shape::Sphere(0.5),
        density: 6.,
        weight: 1.,
        min_scale: 1.,
        max_scale: 1.,
    };
    const BLOCK: Family = Family {
        shape: Shape::Box(Vec3::new(1., 2., 3.)),
        weight: 3.,
        density: 2.,
        ..BALL
    };
    const CYLINDER: Family = Family {
        shape: Shape::Cylinder {
            radius: 0.25,
            height: 1.,
        },
        min_scale: 2.,
        max_scale: 2.,
        ..BALL
    };

    #[test]
    fn homogeneous_mass_inertia_and_collision_shape() {
        let mut rng = Rng::new(12);
        let ball = sample(&[BALL], &mut rng).unwrap();
        assert_eq!(ball.position, Vec3::ZERO);
        assert_eq!(ball.velocity, Vec3::ZERO);
        assert_eq!(ball.radius, 0.5);
        assert!(ball.cuboid.is_none());
        assert!((ball.mass() - PI).abs() < 1e-12);
        assert!((ball.inertia - Vec3::new(1., 1., 1.) * (PI / 10.)).norm() < 1e-12);
        let block = sample(&[BLOCK], &mut rng).unwrap();
        assert_eq!(block.cuboid.unwrap().lengths(), Vec3::new(1., 2., 3.));
        assert_eq!(block.radius, 0.);
        assert_eq!(block.mass(), 12.);
        assert_eq!(block.inertia, Vec3::new(13., 10., 5.));
    }

    #[test]
    fn scaled_flat_cylinder_has_axial_and_transverse_inertia() {
        let body = sample(&[CYLINDER], &mut Rng::new(12)).unwrap();
        let cylinder = body.cylinder.unwrap();
        assert_eq!(cylinder.radius(), 0.5);
        assert_eq!(cylinder.height(), 2.);
        assert!(body.capsule.is_none() && body.cuboid.is_none() && body.radius == 0.);
        let mass = 3. * PI;
        let transverse = mass * (3. * 0.25 + 4.) / 12.;
        assert!((body.mass() - mass).abs() < 1e-12);
        assert!((body.inertia - Vec3::new(transverse, transverse, mass / 8.)).norm() < 1e-12);
    }

    #[test]
    fn seeded_weighted_mixture_and_uniform_scale() {
        let families = [
            BALL,
            Family {
                min_scale: 0.5,
                max_scale: 1.5,
                ..BLOCK
            },
        ];
        let mut rng = Rng::new(907);
        let mut reference = Rng::new(907);
        let mut balls = 0;
        for _ in 0..1024 {
            let body = sample(&families, &mut rng).unwrap();
            let sphere = reference.uniform() < 0.25;
            let scale = 0.5 + reference.uniform();
            assert_eq!(body.radius > 0., sphere);
            if sphere {
                balls += 1;
            } else {
                let lengths = body.cuboid.unwrap().lengths();
                assert!((lengths - Vec3::new(1., 2., 3.) * scale).norm() < 1e-12);
                assert!((body.mass() - 12. * scale.powi(3)).abs() < 1e-12);
                assert!((body.inertia.z - 5. * scale.powi(5)).abs() < 1e-12);
            }
        }
        assert!(balls > 0 && balls < 1024);
    }

    #[test]
    fn invalid_mixtures_preserve_rng_and_zero_weight_is_skipped() {
        let mut rng = Rng::new(5);
        assert!(sample(&[], &mut rng).is_none());
        let disabled = Family { weight: 0., ..BALL };
        assert!(sample(&[disabled], &mut rng).is_none());
        for invalid in [
            Family {
                shape: Shape::Sphere(-1.),
                ..BALL
            },
            Family {
                shape: Shape::Box(Vec3::X),
                ..BLOCK
            },
            Family {
                shape: Shape::Cylinder {
                    radius: 1.,
                    height: 0.,
                },
                ..CYLINDER
            },
            Family {
                max_scale: 1e70,
                ..CYLINDER
            },
            Family {
                density: f64::INFINITY,
                ..BALL
            },
            Family {
                min_scale: 2.,
                ..BLOCK
            },
            Family {
                max_scale: 1e70,
                ..BALL
            },
            Family {
                weight: f64::NAN,
                ..BALL
            },
            Family {
                weight: -1.,
                ..BLOCK
            },
        ] {
            assert!(sample(&[BALL, invalid], &mut rng).is_none());
        }
        assert_eq!(rng.uniform(), Rng::new(5).uniform());
        let huge = Family {
            weight: f64::MAX,
            ..BLOCK
        };
        assert!(sample(&[disabled, huge, huge, disabled], &mut rng)
            .unwrap()
            .cuboid
            .is_some());
    }
}
