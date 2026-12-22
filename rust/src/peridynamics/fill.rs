//! Homogeneous particle clouds following ChPeridynamics::Fill, FillBox
//! and FillSphere. Density is assigned by the receiving material.
use super::{Error, Node, Vec3};
use crate::math::Frame;
use std::collections::HashSet;

mod lattice;

const MAX_NODES: usize = 100_000;

/// Local coordinates for the initial stress-free cloud.
#[derive(Debug, Clone, Copy)]
pub enum Shape<'a> {
    /// Full lengths. Randomness is a fraction of spacing from zero to one inclusive.
    /// The jitter draws come from ChRandom restarted with
    /// `ChRandom::SetSeed(seed)`, three per node in z, y, x order.
    Box {
        lengths: Vec3,
        randomness: f64,
        seed: u32,
    },
    Sphere {
        radius: f64,
    },
    /// Grid-sampled cylinder along local Z, using full height.
    Cylinder {
        radius: f64,
        height: f64,
    },
    /// Caller-sampled local coordinates and total volume in cubic meters.
    /// Supply boundary flags on the returned nodes if contact is desired.
    Points {
        points: &'a [Vec3],
        volume: f64,
    },
}

/// Uniform sampling parameters, in meters with dimensionless scale factors.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Fill {
    pub spacing: f64,
    pub frame: Frame,
    pub horizon_factor: f64,
    pub collision_factor: f64,
}

/// Generated nodes and dimensions for the bond and contact solvers.
#[derive(Debug, Clone, PartialEq)]
pub struct Cloud {
    pub nodes: Vec<Node>,
    pub horizon: f64,
    pub collision_radius: f64,
}

impl Fill {
    /// Chrono's default scale factors for a box or sphere.
    pub fn new(spacing: f64) -> Self {
        Self {
            spacing,
            frame: Frame::IDENTITY,
            horizon_factor: 1.6,
            collision_factor: 0.3,
        }
    }

    /// Transform a local cloud into world space, splitting the exact shape
    /// volume evenly among all retained nodes. Reject empty clouds, duplicate
    /// positions after transformation and requests over 100,000 nodes.
    pub fn generate(self, shape: Shape<'_>) -> Result<Cloud, Error> {
        let horizon = self.horizon_factor * self.spacing;
        let collision_radius = self.collision_factor * self.spacing;
        if ![self.spacing, horizon, collision_radius]
            .iter()
            .all(|v| v.is_finite() && *v > 0.)
            || !(2. * collision_radius).is_finite()
            || !self.frame.position.is_finite()
            || !self.frame.rotation.is_finite()
            || self.frame.rotation.norm() < f64::MIN_POSITIVE
        {
            return Err(Error::InvalidInput);
        }
        let frame = Frame::new(self.frame.position, self.frame.rotation);
        let (sites, total) = match shape {
            Shape::Cylinder { radius, height } => {
                use crate::sampling::{self, Axis, Volume};
                let s = self.spacing;
                let width = (2. * radius / s).round() + 1.;
                let layers = (height / s).round() + 1.;
                if ![radius, height].iter().all(|v| v.is_finite() && *v > 0.)
                    || width * width * layers > (8 * MAX_NODES) as f64
                {
                    return Err(Error::InvalidInput);
                }
                let cylinder = Volume::Cylinder {
                    axis: Axis::Z,
                    radius,
                    half_height: height * 0.5,
                };
                let points = sampling::grid(Vec3::ZERO, cylinder, Vec3::new(s, s, s))
                    .ok_or(Error::InvalidInput)?;
                if points.is_empty() || points.len() > MAX_NODES {
                    return Err(Error::InvalidInput);
                }
                (
                    points.into_iter().map(|p| (p, false)).collect(),
                    std::f64::consts::PI * radius * radius * height,
                )
            }
            Shape::Points { points, volume } => {
                if points.is_empty() || points.len() > MAX_NODES {
                    return Err(Error::InvalidInput);
                }
                (points.iter().copied().map(|p| (p, false)).collect(), volume)
            }
            other => lattice::generate(other, self.spacing)?,
        };
        let volume = total / sites.len() as f64;
        if !volume.is_finite() || volume <= 0. {
            return Err(Error::InvalidInput);
        }
        let mut nodes = Vec::with_capacity(sites.len());
        let mut seen = HashSet::with_capacity(sites.len());
        for (local, boundary) in sites {
            let position = frame.transform_point(local);
            // Signed zero is the same coordinate for collision purposes.
            let key =
                [position.x, position.y, position.z].map(|x| if x == 0. { 0 } else { x.to_bits() });
            if !position.is_finite() || !seen.insert(key) {
                return Err(Error::InvalidInput);
            }
            nodes.push(Node {
                position,
                velocity: Vec3::ZERO,
                volume,
                fixed: false,
                boundary,
            });
        }
        Ok(Cloud {
            nodes,
            horizon,
            collision_radius,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sampling::{self, Axis, Volume};
    #[test]
    fn cylinder_from_sampler_preserves_total_volume_and_order() {
        let shape = Volume::Cylinder {
            axis: Axis::Z,
            radius: 1.,
            half_height: 1.,
        };
        let points = sampling::grid(Vec3::ZERO, shape, Vec3::new(0.5, 0.5, 0.5)).unwrap();
        let volume = std::f64::consts::TAU;
        let cloud = Fill::new(0.5)
            .generate(Shape::Points {
                points: &points,
                volume,
            })
            .unwrap();
        assert_eq!(
            cloud,
            Fill::new(0.5)
                .generate(Shape::Cylinder {
                    radius: 1.,
                    height: 2.
                })
                .unwrap()
        );
        assert_eq!(cloud.nodes.len(), 65);
        for (node, p) in cloud.nodes.iter().zip(points) {
            assert_eq!(node.position, p);
            assert!(!node.boundary);
            assert_eq!(node.volume, volume / 65.);
        }
    }

    #[test]
    fn coincident_points_after_rounding_are_invalid() {
        let mut fill = Fill::new(1.);
        fn points(p: &[Vec3]) -> Shape<'_> {
            Shape::Points {
                points: p,
                volume: 1.,
            }
        }
        assert_eq!(
            fill.generate(points(&[Vec3::ZERO, -Vec3::ZERO])),
            Err(Error::InvalidInput)
        );
        fill.frame.position = Vec3::X * 1e20;
        assert_eq!(
            fill.generate(points(&[Vec3::ZERO, Vec3::X])),
            Err(Error::InvalidInput)
        );
    }
}
