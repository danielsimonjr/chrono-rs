//! Disc contact queries from Chrono Vehicle's ChTire.cpp (Project Chrono,
//! Radu Serban, BSD-3-Clause). Coordinates are in the ISO world frame.
use super::Terrain;
use crate::math::Vec3;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DiscMethod {
    /// Project the center onto a plane sampled below the disc.
    Single,
    /// Average the penetrating projections at four locations around the center.
    FourPoints,
    /// Integrate vertical overlaps across the disc diameter.
    Envelope,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DiscError {
    /// Invalid dimensions, center coordinates or non-unit axle direction.
    InvalidInput,
    /// A terrain sample or intermediate calculation was not representable.
    InvalidSample,
}

/// Contact patch in world axes. Lateral is normal cross forward.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DiscContact {
    pub point: Vec3,
    pub normal: Vec3,
    pub forward: Vec3,
    /// Positive penetration in metres.
    pub depth: f64,
    /// Road coefficient after Chrono’s float terrain query, before tire limits.
    pub friction: f64,
}

impl Terrain {
    /// Query a disc with the wheel's local +Y direction supplied as a unit
    /// vector. Radius and width are positive metres. No contact is reported
    /// for a horizontal disc, a submerged center, or a degenerate patch frame.
    /// The patch axes are orthonormal even when the wheel is cambered.
    pub fn disc_contact(
        &self,
        center: Vec3,
        axle: Vec3,
        radius: f64,
        width: f64,
        method: DiscMethod,
    ) -> Result<Option<DiscContact>, DiscError> {
        if !center.is_finite()
            || !axle.is_finite()
            || (axle.norm() - 1.).abs() > 1e-9
            || !radius.is_finite()
            || radius <= 0.
            || !width.is_finite()
            || width <= 0.
        {
            return Err(DiscError::InvalidInput);
        }
        let horizontal = axle.cross(Vec3::Z);
        if horizontal.norm() <= 1e-12 {
            return Ok(None);
        }
        let horizontal = horizontal.normalized();
        let bottom = center + radius * axle.cross(horizontal);
        // ChTire.cpp starts each downward ray one diameter above the
        // probe (one radius for the envelope). Mesh intersections use
        // Bullet scalars, so even a horizontal face depends on this height.
        let offset = match method {
            DiscMethod::Single | DiscMethod::FourPoints => 2. * radius,
            DiscMethod::Envelope => radius,
        };
        let at_disc = |p: Vec3| {
            self.find_point(p + offset * Vec3::Z)
                .ok_or(DiscError::InvalidSample)
                .map(|hit| hit.unwrap_or_else(|| self.fallback(p.x, p.y)))
        };
        let surface = at_disc(bottom)?;
        if center.z <= surface.height {
            return Ok(None);
        }
        let projected = surface.normal - axle.dot(surface.normal) * axle;
        let scale = projected.norm();
        if scale <= 1e-12 {
            return Ok(None);
        }
        let direction = projected / scale;
        let (point, depth) = match method {
            DiscMethod::Single => {
                // Chrono measures the projected radius before normalizing
                // the projected normal. This matters for a cambered wheel.
                let distance = (center - surface.point).dot(direction);
                (
                    center - distance * direction,
                    radius * scale.min(1.) - distance.abs(),
                )
            }
            DiscMethod::FourPoints => {
                let forward = axle.cross(direction).normalized();
                let dx = (0.1 * radius) * forward;
                let dy = (0.3 * width) * direction.cross(forward);
                let mut normal = direction;
                let mut sum = Vec3::ZERO;
                let mut depth = 0.;
                let mut count = 0.;
                for a in [center + dx, center - dx, center + dy, center - dy] {
                    // ChTire::LineCircleIntersection with dir = -1.
                    let w = a - center;
                    let b = normal.dot(w);
                    let delta = b * b - (w.norm_squared() - radius * radius);
                    if !delta.is_finite() {
                        return Err(DiscError::InvalidSample);
                    }
                    if delta < 0. {
                        continue;
                    }
                    let rim = a + (b - delta.sqrt()) * normal;
                    let p = a - (a - surface.point).dot(normal) * normal;
                    let overlap = (rim - a).norm() - (p - a).norm();
                    if !overlap.is_finite() {
                        return Err(DiscError::InvalidSample);
                    }
                    if overlap <= 0. {
                        continue;
                    }
                    // Chrono updates the normal after each accepted probe,
                    // but keeps the initial plane point for projections.
                    let sample = at_disc(p)?;
                    normal = sample.normal;
                    sum += sample.point;
                    depth += overlap;
                    count += 1.;
                }
                if count == 0. {
                    return Ok(None);
                }
                (sum / count, depth / count)
            }
            DiscMethod::Envelope => {
                let step = 2. * radius / 100.;
                let mut sum = 0.;
                for i in 0..=100 {
                    let x = -radius + f64::from(i) * step;
                    let a = center + x * horizontal;
                    let radicand = radius * radius - x * x;
                    // The last x can round just beyond the disc. Chrono's
                    // sqrt then gives NaN and the depth > 0 test skips it.
                    if radicand < 0. {
                        continue;
                    }
                    let rim = a.z - radicand.sqrt();
                    let overlap = at_disc(a)?.height - rim;
                    if !overlap.is_finite() {
                        return Err(DiscError::InvalidSample);
                    }
                    sum += overlap.max(0.);
                }
                if sum == 0. {
                    return Ok(None);
                }
                let depth = equivalent_depth(radius, sum * step)?;
                if depth > radius {
                    return Ok(None);
                }
                // Preserve the positive offset and unnormalized projection
                // of ChTire::DiscTerrainCollisionEnvelope.
                (center + (radius - depth) * projected, depth)
            }
        };
        if !depth.is_finite() {
            return Err(DiscError::InvalidSample);
        }
        if depth <= 0. {
            return Ok(None);
        }
        let patch = at_disc(point)?;
        let forward = axle.cross(patch.normal);
        if forward.norm() <= 1e-12 {
            return Ok(None);
        }
        // ChTerrain::GetProperties writes mu through a float reference.
        // Keep the original terrain and its checkpoint at full precision.
        let friction = f64::from(patch.friction as f32);
        if !friction.is_finite() {
            return Err(DiscError::InvalidSample);
        }
        Ok(Some(DiscContact {
            point: patch.point,
            normal: patch.normal,
            forward: forward.normalized(),
            depth,
            friction,
        }))
    }
}

// Interpolate the first bracket in ChTire::ConstructAreaDepthTable (90
// points). ChFunctionInterp clamps above the final knot by default.
fn equivalent_depth(radius: f64, area: f64) -> Result<f64, DiscError> {
    if !area.is_finite() || area <= 0. {
        return Err(DiscError::InvalidSample);
    }
    let step = radius / 89.;
    let (mut a0, mut d0) = (0., 0.);
    for i in 1..=89 {
        let d = f64::from(i) * step;
        let angle = 2. * (1. - d / radius).acos();
        let a = 0.5 * radius * radius * (angle - angle.sin());
        if !a.is_finite() || a <= a0 {
            return Err(DiscError::InvalidSample);
        }
        if area <= a {
            return Ok(d0 + (d - d0) * (area - a0) / (a - a0));
        }
        (a0, d0) = (a, d);
    }
    Ok(d0)
}
