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

// Match the radius conversion and squared detection limit of
// Primitive::scalar_direct, even when users change the setup in stages.
pub(super) fn validate_envelopes(
    [node, sphere]: [f64; 2],
    contact: Contact,
    obstacles: &[Obstacle],
) -> Result<(), Error> {
    let narrow = |value: f64| {
        let x = value as f32;
        (x.is_finite() && (value == 0. || x > 0.))
            .then_some(x)
            .ok_or(Error::InvalidInput)
    };
    let a = (contact.radius + f64::from(narrow(node)?)) as f32;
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
    let limit = a + b + 0.3 * a.min(b);
    if !a.is_normal() || !(limit * limit).is_finite() {
        return Err(Error::InvalidInput);
    }
    Ok(())
}

impl System {
    /// Replace the external bodies before stepping. Configure contact first.
    /// Spheres share the cloud's gravity. Boxes are fixed supports.
    pub fn set_obstacles(&mut self, mut bodies: Vec<Obstacle>) -> Result<(), Error> {
        let contact = self.contact.ok_or(Error::InvalidInput)?;
        if self.time != 0. || bodies.len() > 256 {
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
        if let Some(envelopes) = self.projectile_envelopes {
            validate_envelopes(envelopes, contact, &bodies)?;
        }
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
        if self.time != 0. {
            return Err(Error::InvalidInput);
        }
        validate_envelopes(
            envelopes,
            self.contact.ok_or(Error::InvalidInput)?,
            &self.obstacles,
        )?;
        self.projectile_envelopes = Some(envelopes);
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

pub(super) fn hits(model: &System, radius: f64) -> Result<Vec<Hit>, Error> {
    let mut out = Vec::new();
    if model.obstacles.is_empty() {
        return Ok(out);
    }
    let n = model.nodes.len();
    let mut test =
        |a: usize, b: usize, center: Vec3, r: f64, body: Obstacle| -> Result<(), Error> {
            if let (
                true,
                Some([node, sphere]),
                Obstacle::Sphere {
                    position, radius, ..
                },
            ) = (a < n, model.projectile_envelopes, body)
            {
                // The demo registers the projectile first. The dedicated
                // Bullet sphere pair algorithm clears its cache on every query.
                let shape = |r| {
                    Sphere::new(r)
                        .map(Primitive::Sphere)
                        .ok_or(Error::NumericalFailure)
                };
                let frame = |p| Frame::new(p, Quat::IDENTITY);
                let hits = shape(radius)?
                    .scalar_direct(
                        shape(r)?,
                        [frame(position), frame(center)],
                        [sphere, node],
                        [0.; 2],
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
    for (i, node) in model.nodes.iter().enumerate().filter(|(_, v)| v.boundary) {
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
