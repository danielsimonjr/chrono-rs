// Copyright (c) 2016 projectchrono.org. BSD license, see LICENSE.
//! The contact force network of `ChMulticoreVisualizationVSG`
//! (`UpdateNetwork`): which contacts of the last step are drawn, their two
//! half-segments, the value that colors each and its radius. The renderer
//! is [`crate::render::plugins::ForceNetwork`]; the rest of the plugin
//! draws bodies and panels through VSG and has no counterpart here.

use crate::collision::system::RigidContact;
use crate::math::Vec3;

/// `NetworkColoring`: the quantity that colors the network.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum NetworkColoring {
    /// Normal contact force, N.
    #[default]
    NormalForce,
    /// Tangential force over its Coulomb limit.
    CoulombRatio,
    /// Magnitude of the stored tangential displacement, m (smooth contact
    /// with the MultiStep model; 0 otherwise).
    TangentialDisplacement,
}

/// `NetworkAnchor`: the start of the two half-segments.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum NetworkAnchor {
    /// Center of mass of the body.
    #[default]
    BodyCenter,
    /// Center of the contact shape.
    ShapeCenter,
}

/// `SetNetworkRadius`.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub enum NetworkRadius {
    /// 0.1 times the median body size.
    #[default]
    Automatic,
    /// A constant radius, m; one that is not above 0 is automatic.
    Constant(f64),
    /// From `radius[0]` at the normal force `force[0]` to `radius[1]` at
    /// `force[1]`, clamped.
    Scaled { radius: [f64; 2], force: [f64; 2] },
}

/// The settings of the network and of its region filter, with the defaults
/// of the plugin.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct NetworkOptions {
    /// `SetNetworkColoring`.
    pub coloring: NetworkColoring,
    /// The values mapped to the first and last color. An empty range (the
    /// default, `[0, 1]` for the Coulomb ratio) is 0 to the largest value.
    pub range: Option<[f64; 2]>,
    pub radius: NetworkRadius,
    /// `SetNetworkForceThreshold`: the normal force that a contact must
    /// pass, N, or with `relative` a multiple of the mean positive one (0).
    pub threshold: f64,
    pub relative: bool,
    /// `SetNetworkMaxHalfLength`, m; not above 0 for the median body size.
    pub max_half_length: f64,
    /// `SetNetworkAnchor`.
    pub anchor: NetworkAnchor,
    /// `SetBodySizeFactor`: a body larger than this many median sizes
    /// anchors no half-segment (10).
    pub size_factor: f64,
    /// `SetRegionSlab`: a point, a normal and the half-thickness, m.
    pub slab: Option<(Vec3, Vec3, f64)>,
    /// `SetRegionBox`: the lower and upper corner.
    pub region: Option<(Vec3, Vec3)>,
}

impl Default for NetworkOptions {
    fn default() -> Self {
        Self {
            coloring: NetworkColoring::NormalForce,
            range: None,
            radius: NetworkRadius::Automatic,
            threshold: 0.,
            relative: false,
            max_half_length: 0.,
            anchor: NetworkAnchor::BodyCenter,
            size_factor: 10.,
            slab: None,
            region: None,
        }
    }
}

impl NetworkOptions {
    /// Every number finite, a slab normal that is not zero and a size
    /// factor that is not negative.
    pub fn valid(&self) -> bool {
        let radius = match self.radius {
            NetworkRadius::Automatic => [0.; 4],
            NetworkRadius::Constant(r) => [r, 0., 0., 0.],
            NetworkRadius::Scaled { radius, force } => [radius[0], radius[1], force[0], force[1]],
        };
        let slab = self.slab.is_none_or(|(p, n, h)| {
            p.is_finite()
                && n.is_finite()
                && length(n) > 0.
                && length(n).is_finite()
                && h.is_finite()
        });
        let region = self
            .region
            .is_none_or(|(lo, hi)| lo.is_finite() && hi.is_finite());
        radius
            .iter()
            .chain(self.range.iter().flatten())
            .chain([&self.threshold, &self.max_half_length, &self.size_factor])
            .all(|v| v.is_finite())
            && self.size_factor >= 0.
            && slab
            && region
    }

    // InRegion.
    fn contains(&self, p: Vec3) -> bool {
        let slab = self.slab.is_none_or(|(point, normal, half)| {
            let n = normal * (1. / length(normal));
            (p - point).dot(n).abs() <= half
        });
        let region = self.region.is_none_or(|(lo, hi)| {
            p.x >= lo.x && p.y >= lo.y && p.z >= lo.z && p.x <= hi.x && p.y <= hi.y && p.z <= hi.z
        });
        slab && region
    }
}

/// One half-segment of the network.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct NetworkSegment {
    pub from: Vec3,
    pub to: Vec3,
    /// The coloring quantity.
    pub value: f64,
    /// Radius, m.
    pub radius: f64,
}

/// The network after a step.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ForceNetwork {
    pub segments: Vec<NetworkSegment>,
    /// Contacts with at least one half-segment.
    pub contacts: usize,
    /// The values mapped to the first and last color.
    pub range: [f64; 2],
    /// `GetMedianBodySize`, m: of the bodies that are not fixed.
    pub median_body_size: f64,
}

// What a system gives for every contact.
pub(super) struct ContactLoad {
    pub contact: RigidContact,
    pub normal: f64,
    pub tangential: f64,
    pub friction: f64,
    pub displacement: f64,
}

// The bodies and shapes of a system: the center, the size (0 without
// shapes) and the active flag of each body, the center and the body of each
// shape.
pub(super) struct NetworkBodies<'a> {
    pub center: Vec<Vec3>,
    pub size: Vec<f64>,
    pub active: Vec<bool>,
    pub shapes: &'a [Vec3],
    pub shape_body: Vec<usize>,
}

fn length(v: Vec3) -> f64 {
    (v.x * v.x + v.y * v.y + v.z * v.z).sqrt()
}

// UpdateNetwork.
pub(super) fn network(
    options: &NetworkOptions,
    loads: &[ContactLoad],
    bodies: &NetworkBodies,
) -> Option<ForceNetwork> {
    if !options.valid() {
        return None;
    }
    let mut sizes: Vec<f64> = bodies
        .size
        .iter()
        .zip(&bodies.active)
        .filter(|(s, active)| **s > 0. && **active)
        .map(|(s, _)| *s)
        .collect();
    sizes.sort_by(f64::total_cmp);
    let median = sizes.get(sizes.len() / 2).copied().unwrap_or(0.);
    let limit = options.size_factor * median;
    let anchors = |b: usize| bodies.size[b] > 0. && bodies.size[b] <= limit;
    let threshold = if options.relative {
        let positive: Vec<f64> = loads.iter().map(|l| l.normal).filter(|f| *f > 0.).collect();
        if positive.is_empty() {
            0.
        } else {
            options.threshold * positive.iter().sum::<f64>() / positive.len() as f64
        }
    } else {
        options.threshold
    };
    let longest = if options.max_half_length > 0. {
        options.max_half_length
    } else {
        median
    };
    let radius = |force: f64| match options.radius {
        NetworkRadius::Constant(r) if r > 0. => r,
        NetworkRadius::Scaled {
            radius: [r0, r1],
            force: [f0, f1],
        } => {
            let t = if f1 > f0 {
                ((force - f0) / (f1 - f0)).clamp(0., 1.)
            } else {
                1.
            };
            r0 + t * (r1 - r0)
        }
        _ => 0.1 * median,
    };
    let mut out = ForceNetwork {
        median_body_size: median,
        ..ForceNetwork::default()
    };
    let mut largest = 0f64;
    for l in loads {
        if l.normal <= 0. || l.normal <= threshold {
            continue;
        }
        let c = &l.contact;
        let point = (c.point_a + c.point_b) * 0.5;
        if !options.contains(point) {
            continue;
        }
        let (b1, b2) = c.bodies;
        let start = match options.anchor {
            NetworkAnchor::BodyCenter => [bodies.center[b1], bodies.center[b2]],
            NetworkAnchor::ShapeCenter => {
                let (mut s1, mut s2) = c.shapes;
                if *bodies.shape_body.get(s1)? != b1 {
                    std::mem::swap(&mut s1, &mut s2);
                }
                [*bodies.shapes.get(s1)?, *bodies.shapes.get(s2)?]
            }
        };
        let drawn = [b1, b2].map(anchors);
        let near = start.map(|s| length(point - s) <= longest);
        if !(drawn[0] && near[0]) && !(drawn[1] && near[1]) {
            continue;
        }
        let value = match options.coloring {
            NetworkColoring::NormalForce => l.normal,
            NetworkColoring::CoulombRatio if l.friction > 0. => {
                l.tangential / (l.friction * l.normal)
            }
            NetworkColoring::CoulombRatio => 0.,
            NetworkColoring::TangentialDisplacement => l.displacement,
        };
        largest = largest.max(value);
        let radius = radius(l.normal);
        let segment = |from, to| NetworkSegment {
            from,
            to,
            value,
            radius,
        };
        if drawn[0] && near[0] {
            out.segments.push(segment(start[0], point));
        }
        if drawn[1] && near[1] {
            out.segments.push(segment(point, start[1]));
        }
        out.contacts += 1;
    }
    let given = options.range.unwrap_or(match options.coloring {
        NetworkColoring::CoulombRatio => [0., 1.],
        _ => [0., 0.],
    });
    out.range = if given[1] > given[0] {
        given
    } else {
        [0., if largest > 0. { largest } else { 1. }]
    };
    Some(out)
}
