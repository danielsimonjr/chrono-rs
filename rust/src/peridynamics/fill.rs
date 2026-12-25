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

impl Cloud {
    /// The mass of each node in kg for a total mass of `total` kg, as
    /// ChPeridynamics::Fill gives each node mass / sample count. The node
    /// mass of ChPeridynamics::FillBox, layered or not, is the same with the
    /// total lengths.x * lengths.y * lengths.z * density, so a shared node
    /// of the layered box keeps the full mass on half the volume. For
    /// [super::System::new_composite]; rejects a total that is not finite and
    /// positive.
    pub fn masses(&self, total: f64) -> Result<Vec<f64>, Error> {
        let mass = total / self.nodes.len() as f64;
        if !(total.is_finite() && mass.is_finite() && mass > 0.) {
            return Err(Error::InvalidInput);
        }
        Ok(vec![mass; self.nodes.len()])
    }
}

/// Layers of a cloud from [Fill::layered_box]: for each node the index of
/// its layer and, for a node whose cell is shared with the next layer, that
/// layer too.
#[derive(Debug, Clone, PartialEq)]
pub struct LayeredCloud {
    pub cloud: Cloud,
    pub layers: Vec<(usize, Option<usize>)>,
}

/// Most layers of [Fill::layered_box].
pub const MAX_LAYERS: usize = 64;

impl Fill {
    /// The layered ChPeridynamics::FillBox: the nodes of
    /// [Shape::Box] (same order, jitter and boundary flags), split along local
    /// x into layers of the given thicknesses (m), measured from the negative
    /// x face. A node whose cell [x0, x0 + spacing) overlaps the end of its
    /// layer by more than 1e-9 of the spacing belongs to the next layer too and keeps half the node volume
    /// (the C++ halves the volume and the volume size and keeps the full mass;
    /// [super::System] derives mass from volume). A node past the last layer
    /// belongs to the last layer.
    ///
    /// With `compiled_quirks` the layers follow the compiled C++: the end of
    /// layer i is the sum of thicknesses i - 1 and i (ChPeridynamics.cpp:294
    /// adds only the previous thickness), a cell that only touches the end of
    /// its layer is shared (ChPeridynamics.cpp:308 compares with >=), and a
    /// node past every layer end keeps the first layer of the previous cell
    /// (the first layer for the first cell). A cell of the last layer that
    /// reaches its end makes the C++ read past its layer list
    /// (ChPeridynamics.cpp:311); that input is rejected.
    pub fn layered_box(
        self,
        lengths: Vec3,
        randomness: f64,
        seed: u32,
        thicknesses: &[f64],
        compiled_quirks: bool,
    ) -> Result<LayeredCloud, Error> {
        if thicknesses.is_empty()
            || thicknesses.len() > MAX_LAYERS
            || !thicknesses.iter().all(|t| t.is_finite() && *t > 0.)
        {
            return Err(Error::InvalidInput);
        }
        let mut cloud = self.generate(Shape::Box {
            lengths,
            randomness,
            seed,
        })?;
        let ends: Vec<f64> = if compiled_quirks {
            (0..thicknesses.len())
                .map(|i| if i > 0 { thicknesses[i - 1] } else { 0. } + thicknesses[i])
                .collect()
        } else {
            thicknesses
                .iter()
                .scan(0., |sum, t| {
                    *sum += t;
                    Some(*sum)
                })
                .collect()
        };
        let s = self.spacing;
        let [nx, ny, nz] = [lengths.x, lengths.y, lengths.z].map(|d| (d / s) as usize);
        // The rounding of the layer ends moves no cell across them.
        let slack = if compiled_quirks { 0. } else { 1e-9 * s };
        let last = ends.len() - 1;
        let mut layers = Vec::with_capacity(cloud.nodes.len());
        let mut first = 0;
        for ix in 0..nx {
            let (xmin, xmax) = (ix as f64 * s, (ix + 1) as f64 * s);
            let mut shared = None;
            let mut start = 0.;
            let mut found = false;
            for (i, &end) in ends.iter().enumerate() {
                if xmin >= start - slack && xmin < end - slack {
                    first = i;
                    found = true;
                    let overlaps = if compiled_quirks {
                        xmax >= end
                    } else {
                        xmax > end + slack
                    };
                    if overlaps {
                        if i < last {
                            shared = Some(i + 1);
                        } else if compiled_quirks {
                            return Err(Error::InvalidInput);
                        }
                    }
                    break;
                }
                start = end;
            }
            if !found && !compiled_quirks {
                first = last;
            }
            for _ in 0..ny * nz {
                layers.push((first, shared));
            }
        }
        for (node, (_, shared)) in cloud.nodes.iter_mut().zip(&layers) {
            if shared.is_some() {
                node.volume *= 0.5;
            }
        }
        Ok(LayeredCloud { cloud, layers })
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
