//! External bodies used by demo_PERI_fracture. Contact includes exact
//! touching and embedded sphere centers, including inside a fixed box.
use super::*;
use crate::{
    geometry::{Cuboid, Primitive, Sphere},
    math::{Frame, Quat},
};

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Obstacle {
    /// A homogeneous solid sphere. Spin is world angular velocity in rad/s.
    Sphere {
        position: Vec3,
        velocity: Vec3,
        spin: Vec3,
        radius: f64,
        mass: f64,
    },
    /// A stationary oriented box with full side lengths in meters.
    Box {
        position: Vec3,
        lengths: Vec3,
        rotation: Quat,
    },
}

fn narrow(value: f64) -> Result<f32, Error> {
    let x = value as f32;
    (x.is_finite() && (value == 0. || x > 0.))
        .then_some(x)
        .ok_or(Error::InvalidInput)
}

/// Check the node spheres (radius, envelope) and the boxes of the scalar
/// fragment queries.
pub(super) fn validate_fragments(
    spheres: &[(f64, f64)],
    [node, envelope, margin]: [f64; 3],
    obstacles: &[Obstacle],
) -> Result<(), Error> {
    narrow(node)?;
    let envelope = narrow(envelope)?;
    let margin = narrow(margin)?;
    for &(r, node) in spheres {
        let radius = (r + f64::from(narrow(node)?)) as f32;
        let largest = radius.max(envelope + margin);
        let limit = radius + largest + 0.3 * radius;
        if !radius.is_normal() || !(limit * limit).is_finite() {
            return Err(Error::InvalidInput);
        }
    }
    for &obstacle in obstacles {
        if let Obstacle::Box {
            position,
            lengths,
            rotation,
        } = obstacle
        {
            let shape = Primitive::Cuboid(Cuboid::new(lengths).ok_or(Error::InvalidInput)?);
            shape
                .scalar_proxy_bounds(Frame::new(position, rotation), envelope, margin)
                .ok_or(Error::InvalidInput)?;
        }
    }
    Ok(())
}

// Match the radius conversion and squared detection limit of
// Primitive::scalar_direct, even when users change the setup in stages.
pub(super) fn validate_envelopes(
    spheres: &[(f64, f64)],
    [node, sphere]: [f64; 2],
    obstacles: &[Obstacle],
) -> Result<(), Error> {
    narrow(node)?;
    let envelope = narrow(sphere)?;
    let mut b = envelope;
    for body in obstacles {
        if let Obstacle::Sphere { radius, .. } = body {
            let outer = (*radius + f64::from(envelope)) as f32;
            if !outer.is_normal() {
                return Err(Error::InvalidInput);
            }
            b = b.max(outer);
        }
    }
    for &(r, node) in spheres {
        let a = (r + f64::from(narrow(node)?)) as f32;
        let limit = a + b + 0.3 * a.min(b);
        if !a.is_normal() || !(limit * limit).is_finite() {
            return Err(Error::InvalidInput);
        }
    }
    Ok(())
}

impl System {
    /// Replace the external bodies before stepping. Configure contact first.
    /// Spheres share the cloud's gravity. Boxes are fixed supports.
    pub fn set_obstacles(&mut self, mut bodies: Vec<Obstacle>) -> Result<(), Error> {
        if self.contact.is_none() || self.time != 0. || bodies.len() > 256 {
            return Err(Error::InvalidInput);
        }
        for body in &mut bodies {
            match body {
                Obstacle::Sphere {
                    position,
                    velocity,
                    spin,
                    radius,
                    mass,
                } => {
                    let inertia = 0.4 * *mass * *radius * *radius;
                    if !position.is_finite()
                        || !velocity.is_finite()
                        || !spin.is_finite()
                        || ![*radius, *mass, inertia]
                            .iter()
                            .all(|v| v.is_finite() && *v > 0. && v.recip().is_finite())
                    {
                        return Err(Error::InvalidInput);
                    }
                }
                Obstacle::Box {
                    position,
                    lengths,
                    rotation,
                } => {
                    if !position.is_finite()
                        || Cuboid::new(*lengths).is_none()
                        || !rotation.is_finite()
                        || rotation.norm() < f64::MIN_POSITIVE
                    {
                        return Err(Error::InvalidInput);
                    }
                    *rotation = rotation.normalized();
                }
            }
        }
        self.validate_spheres(&bodies)?;
        self.obstacles = bodies;
        Ok(())
    }

    /// Use scalar Bullet sphere queries between exposed nodes and moving
    /// spheres. Supply the node and projectile envelopes in meters before
    /// stepping. A positive gap within the combined envelope permits approach
    /// up to first touch within this step. Other pair types are unchanged.
    /// Positive envelopes must remain positive in scalar precision, and
    /// the squared collision search radius must be finite in that precision.
    /// With no call the default stays exact geometric overlap in f64.
    pub fn set_projectile_envelopes(&mut self, envelopes: [f64; 2]) -> Result<(), Error> {
        if self.time != 0. || self.contact.is_none() {
            return Err(Error::InvalidInput);
        }
        let previous = self.projectile_envelopes.replace(envelopes);
        if let Err(error) = self.validate_spheres(&self.obstacles) {
            self.projectile_envelopes = previous;
            return Err(error);
        }
        Ok(())
    }

    /// Enable fresh scalar Bullet queries for exposed nodes against fixed
    /// boxes and against one another, except across intact bonds. Specify
    /// `[node_envelope, box_envelope, box_safe_margin]` in meters after
    /// setting contact and before stepping. The box must retain a positive
    /// core in scalar precision. Use `set_projectile_envelopes` separately
    /// for moving spheres. The default is geometric overlap in f64.
    pub fn set_fragment_envelopes(&mut self, envelopes: [f64; 3]) -> Result<(), Error> {
        if self.time != 0. || self.contact.is_none() {
            return Err(Error::InvalidInput);
        }
        let previous = self.fragment_envelopes.replace(envelopes);
        if let Err(error) = self.validate_spheres(&self.obstacles) {
            self.fragment_envelopes = previous;
            return Err(error);
        }
        Ok(())
    }

    pub fn obstacles(&self) -> &[Obstacle] {
        &self.obstacles
    }
}

pub(super) struct Hit {
    pub a: usize,
    pub b: usize,
    pub normal: Vec3,
    pub point: Vec3,
    pub penetration: f64,
}

// Return the normal from the obstacle toward a sphere center and the
// signed distance to its surface. Interior points use the nearest exit.
fn surface(body: Obstacle, center: Vec3) -> (Vec3, f64) {
    match body {
        Obstacle::Sphere {
            position, radius, ..
        } => {
            let d = center - position;
            (d.normalized(), d.norm() - radius)
        }
        Obstacle::Box {
            position,
            lengths,
            rotation,
        } => {
            let p = rotation.conjugate().rotate(center - position);
            let h = lengths * 0.5;
            let q = Vec3::new(
                p.x.clamp(-h.x, h.x),
                p.y.clamp(-h.y, h.y),
                p.z.clamp(-h.z, h.z),
            );
            let offset = p - q;
            let distance = offset.norm();
            if distance > 0. {
                return (rotation.rotate(offset / distance), distance);
            }
            let faces = [
                (h.x - p.x.abs(), Vec3::X * p.x.signum()),
                (h.y - p.y.abs(), Vec3::Y * p.y.signum()),
                (h.z - p.z.abs(), Vec3::Z * p.z.signum()),
            ];
            let (depth, axis) = faces
                .into_iter()
                .min_by(|a, b| a.0.total_cmp(&b.0))
                .unwrap();
            (rotation.rotate(axis), -depth)
        }
    }
}

pub(super) fn hits(model: &System) -> Result<Vec<Hit>, Error> {
    let mut out = Vec::new();
    if model.obstacles.is_empty() {
        return Ok(out);
    }
    let n = model.nodes.len();
    let mut test =
        |a: usize, b: usize, center: Vec3, r: f64, body: Obstacle| -> Result<(), Error> {
            // Query in registration order (external body first).
            let scalar = match (body, model.projectile_envelopes, model.fragment_envelopes) {
                (
                    Obstacle::Sphere {
                        position, radius, ..
                    },
                    Some([node, sphere]),
                    _,
                ) if a < n => Some((
                    Primitive::Sphere(Sphere::new(radius).ok_or(Error::NumericalFailure)?),
                    Frame::new(position, Quat::IDENTITY),
                    [
                        sphere,
                        model.sphere(a, node).ok_or(Error::NumericalFailure)?.1,
                    ],
                    0.,
                )),
                (
                    Obstacle::Box {
                        position,
                        lengths,
                        rotation,
                    },
                    _,
                    Some([node, envelope, margin]),
                ) if a < n => Some((
                    Primitive::Cuboid(Cuboid::new(lengths).ok_or(Error::NumericalFailure)?),
                    Frame::new(position, rotation),
                    [
                        envelope,
                        model.sphere(a, node).ok_or(Error::NumericalFailure)?.1,
                    ],
                    margin,
                )),
                _ => None,
            };
            if let Some((shape, frame, envelopes, margin)) = scalar {
                let hits = shape
                    .scalar_direct(
                        Primitive::Sphere(Sphere::new(r).ok_or(Error::NumericalFailure)?),
                        [frame, Frame::new(center, Quat::IDENTITY)],
                        envelopes,
                        [margin, 0.],
                        &mut Default::default(),
                    )
                    .ok_or(Error::NumericalFailure)?;
                if let Some(hit) = hits.first() {
                    if cfg!(target_arch = "wasm32") && out.len() >= 250_000 {
                        return Err(Error::NumericalFailure);
                    }
                    out.push(Hit {
                        a,
                        b,
                        point: hit.point_a,
                        normal: -hit.normal,
                        penetration: -hit.depth,
                    });
                }
                return Ok(());
            }
            let (outward, distance) = surface(body, center);
            let penetration = r - distance;
            if !penetration.is_finite() {
                return Err(Error::NumericalFailure);
            }
            if penetration < 0. {
                return Ok(());
            }
            let point = center + outward * (0.5 * penetration - r);
            if !point.is_finite()
                || !outward.is_finite()
                || (cfg!(target_arch = "wasm32") && out.len() >= 250_000)
            {
                return Err(Error::NumericalFailure);
            }
            // The outward normal acts on the sphere, which may be either end.
            let normal = if a < b { -outward } else { outward };
            out.push(Hit {
                a: a.min(b),
                b: a.max(b),
                normal,
                point,
                penetration,
            });
            Ok(())
        };
    let exposed = model.exposed();
    for (i, node) in model.nodes.iter().enumerate().filter(|(i, _)| exposed[*i]) {
        let Some((radius, _)) = model.sphere(i, 0.) else {
            continue;
        };
        for (j, &body) in model.obstacles.iter().enumerate() {
            if !node.fixed || matches!(body, Obstacle::Sphere { .. }) {
                test(i, n + j, node.position, radius, body)?;
            }
        }
    }
    for (i, &left) in model.obstacles.iter().enumerate() {
        for (j, &right) in model.obstacles.iter().enumerate().skip(i + 1) {
            if let Obstacle::Sphere {
                position, radius, ..
            } = left
            {
                test(n + i, n + j, position, radius, right)?;
            } else if let Obstacle::Sphere {
                position, radius, ..
            } = right
            {
                test(n + j, n + i, position, radius, left)?;
            }
        }
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn box_distance_includes_edges_corners_and_embedded_centers() {
        let body = Obstacle::Box {
            position: Vec3::ZERO,
            lengths: Vec3::new(2., 4., 6.),
            rotation: Quat::IDENTITY,
        };
        for (p, want, axis) in [
            (Vec3::new(0., -1.75, 0.), -0.25, -Vec3::Y),
            (Vec3::new(0., 0., 3.), 0., Vec3::Z),
            (Vec3::new(4., -6., 0.), 5., Vec3::new(3., -4., 0.) / 5.),
            (Vec3::new(-2., 4., 5.), 3., Vec3::new(-1., 2., 2.) / 3.),
        ] {
            let (normal, distance) = surface(body, p);
            assert!((normal - axis).norm() < 1e-14);
            assert!((distance - want).abs() < 1e-14);
        }
    }
}
