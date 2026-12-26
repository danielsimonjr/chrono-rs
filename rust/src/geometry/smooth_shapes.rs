//! The convex shapes of `ChCollisionModelBullet::Populate` that only the general narrow phase of Bullet collides:
//! `cbtPointShape`, `cbtConeShapeZ`, `cbtRoundedBoxShape`, `cbtRoundedCylinderShape`, `cbtMultiSphereShape`,
//! `cbtBarrelShape` and `cbtSegmentShape`.
use super::{
    float_math::{atan, sin_cos},
    mesh::primitive_core,
    scalar::{Core, V},
};
use crate::collision::shape::BarrelShape;
use crate::math::Vec3;

/// The dimensions of a shape in m, without the collision envelope.
#[derive(Clone, Copy, Debug)]
pub(super) enum SmoothShape {
    /// Radius.
    Point(f64),
    /// Radius and height, and the safe margin by which the core lies inside of the cone.
    Cone(f64, f64, f64),
    /// Half lengths and radius of the edges.
    RoundedBox(Vec3, f64),
    /// Radius, half height and radius of the edges.
    RoundedCylinder(f64, f64, f64),
    /// Semiaxes.
    Ellipsoid(Vec3),
    Barrel(BarrelShape),
    /// End points. The safe margin is the sweep radius.
    Segment([Vec3; 2]),
}

/// The support map of a shape in single precision, without its margin.
#[derive(Clone, Copy, Debug)]
pub(super) enum Smooth {
    Point,
    Cone {
        radius: f32,
        half_height: f32,
        /// Sine of the half angle at the apex.
        sine: f32,
    },
    /// Half lengths without the margin, and radius of the edges.
    RoundedBox(V, f32),
    /// Radius and half height without the margin, and radius of the edges.
    RoundedCylinder(f32, f32, f32),
    /// Semiaxes, and the margin that the support map takes off.
    Ellipsoid(V, f32),
    Barrel {
        low: f32,
        high: f32,
        vertical: f32,
        horizontal: f32,
        offset: f32,
    },
    Segment(V, V),
}

impl SmoothShape {
    /// The support map and the margin with the envelope for the safe margin of the model. None when a margin fills the
    /// shape.
    pub(super) fn core(self, envelope: f32, safe: f32) -> Option<(Core<'static>, f32)> {
        let env = f64::from(envelope);
        let full = envelope + safe;
        let (core, margin) = match self {
            Self::Point(radius) => (Smooth::Point, (radius + env) as f32),
            Self::Cone(radius, height, margin) => {
                let slant = (radius * radius + height * height).sqrt();
                let core_height = height - margin * (1. + slant / radius);
                let core_radius = radius * core_height / height;
                let (r, h) = (core_radius as f32, core_height as f32);
                if !(r > 0. && h > 0.) {
                    return None;
                }
                let core = Smooth::Cone {
                    radius: r,
                    half_height: h * 0.5,
                    sine: r / (r * r + h * h).sqrt(),
                };
                (core, (env + margin) as f32)
            }
            Self::RoundedBox(half, edge) => {
                let half = primitive_core(half, envelope, full);
                let edge = edge as f32;
                if edge.is_nan() || [half.0, half.1, half.2].into_iter().any(|x| x < edge) {
                    return None;
                }
                (Smooth::RoundedBox(half, edge), full)
            }
            Self::RoundedCylinder(radius, half_height, edge) => {
                let half = Vec3::new(radius, radius, half_height);
                let half = primitive_core(half, envelope, full);
                let edge = edge as f32;
                if edge.is_nan() || half.0 < edge || half.2 < edge {
                    return None;
                }
                (Smooth::RoundedCylinder(half.0, half.2, edge), full)
            }
            Self::Ellipsoid(axes) => {
                let least = axes.x.min(axes.y).min(axes.z);
                let margin = f64::from(full).min(0.9 * least) as f32;
                let axes = V::narrow(axes + Vec3::new(env, env, env));
                (Smooth::Ellipsoid(axes, margin), margin)
            }
            Self::Segment([p, q]) => (Smooth::Segment(V::narrow(p), V::narrow(q)), full),
            Self::Barrel(b) => {
                let core = Smooth::Barrel {
                    low: (b.y_low - env) as f32,
                    high: (b.y_high + env) as f32,
                    vertical: (b.axis_vert / 2. + env) as f32,
                    horizontal: (b.axis_hor / 2. + env) as f32,
                    offset: b.r_offset as f32,
                };
                (core, full)
            }
        };
        (margin >= 0. && margin.is_finite()).then_some((Core::Smooth(core), margin))
    }
}

// The direction as a unit vector; a tiny one becomes +X.
fn unit(d: V) -> V {
    let square = d.sq();
    if square < f32::EPSILON * f32::EPSILON {
        V(1., 0., 0.)
    } else {
        d * (1. / square.sqrt())
    }
}

impl Smooth {
    /// `localGetSupportingVertexWithoutMargin`.
    pub(super) fn support(self, d: V) -> V {
        match self {
            Self::Point => V::default(),
            Self::Segment(p, q) => {
                if d.sq() < 1e-4 {
                    if p.0 > q.0 {
                        p
                    } else {
                        q
                    }
                } else {
                    let n = d * (1. / d.sq().sqrt());
                    if n.dot(p) > n.dot(q) {
                        p
                    } else {
                        q
                    }
                }
            }
            Self::Cone {
                radius,
                half_height,
                sine,
            } => {
                if d.2 > d.len() * sine {
                    return V(0., 0., half_height);
                }
                let s = (d.0 * d.0 + d.1 * d.1).sqrt();
                if s > f32::EPSILON {
                    let scale = radius / s;
                    V(d.0 * scale, d.1 * scale, -half_height)
                } else {
                    V(0., 0., -half_height)
                }
            }
            Self::RoundedBox(half, edge) => {
                let inner = half - V(edge, edge, edge);
                Core::Box(inner).support(d) + unit(d) * edge
            }
            Self::RoundedCylinder(radius, half_height, edge) => {
                let inner = Core::Cylinder {
                    radius: radius - edge,
                    half_height: half_height - edge,
                };
                inner.support(d) + unit(d) * edge
            }
            Self::Ellipsoid(axes, margin) => {
                let n = unit(d);
                V(n.0 * axes.0, n.1 * axes.1, n.2 * axes.2) - n * margin
            }
            Self::Barrel {
                low,
                high,
                vertical,
                horizontal,
                offset,
            } => {
                // The compiled class divides by zero for a direction along the axis; any point of the rim or the pole
                // is a support point there.
                let radial = (d.2 * d.2 + d.0 * d.0).sqrt();
                let (x, z) = if radial > 0. {
                    (d.0 / radial, d.2 / radial)
                } else {
                    (1., 0.)
                };
                let slope = if d.1 == 0. {
                    0.
                } else {
                    (d.1 * vertical) / (radial * horizontal)
                };
                let [sine, cosine] = sin_cos(atan(slope));
                let y = vertical * sine;
                let at = |y: f32| {
                    let r = horizontal * (1. - (y / vertical) * (y / vertical)).sqrt() + offset;
                    if radial > 0. {
                        let ratio = radial / r;
                        V(d.0 / ratio, y, d.2 / ratio)
                    } else {
                        V(r, y, 0.)
                    }
                };
                if low.abs() < vertical && y < low {
                    at(low)
                } else if high.abs() < vertical && y > high {
                    at(high)
                } else {
                    let r = horizontal * cosine + offset;
                    V(x * r, y, z * r)
                }
            }
        }
    }

    /// Half lengths of the box in the axes of the shape for `cbtTransformAabb`, which adds the margin to it. None for a
    /// shape with another rule.
    pub(super) fn half(self) -> Option<V> {
        match self {
            Self::RoundedBox(half, _) => Some(half),
            Self::RoundedCylinder(radius, half_height, _) => Some(V(radius, radius, half_height)),
            // The box was cached with the default margin of Bullet, before the shape took its own.
            Self::Ellipsoid(axes, _) => Some(V(
                axes.0 - 0.04 + 0.04,
                axes.1 - 0.04 + 0.04,
                axes.2 - 0.04 + 0.04,
            )),
            Self::Point | Self::Cone { .. } | Self::Barrel { .. } | Self::Segment(..) => None,
        }
    }
}
