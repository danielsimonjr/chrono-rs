//! Shared collision detection for the rigid-body contact models.

use super::{Body, Error};
use crate::broadphase::Sweep;
use crate::geometry::{Contact, Primitive, Sphere};
use crate::math::{Frame, Vec3};

/// Resultant rigid contact load in world axes over one accepted step.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ContactLoad {
    /// Total force in newtons, including sliding or static friction.
    pub force: Vec3,
    /// Moment in N·m about the center of mass at the start of the step.
    pub torque: Vec3,
}

impl ContactLoad {
    pub(crate) fn add(&mut self, force: Vec3, arm: Vec3) {
        self.force += force;
        self.torque += arm.cross(force);
    }
}

/// Body IDs are ordered to match the witness points and A-to-B normal.
#[derive(Clone, Copy, Debug)]
pub struct Hit {
    pub a: usize,
    pub b: usize,
    pub contact: Contact,
}

impl Body {
    // Only validated bodies reach the sweep. Spheres don't require a
    // quaternion normalization for every neighbor.
    pub(crate) fn primitive(&self) -> Option<(Primitive, Frame)> {
        let shape = if let Some(s) = self.cuboid {
            Primitive::Cuboid(s)
        } else if let Some(s) = self.capsule {
            Primitive::Capsule(s)
        } else if let Some(s) = self.cylinder {
            Primitive::Cylinder(s)
        } else {
            let frame = Frame {
                position: self.position,
                ..Frame::IDENTITY
            };
            return Some((Primitive::Sphere(Sphere::new(self.radius)?), frame));
        };
        Some((shape, self.frame()))
    }
}

/// Preserve sweep order between pairs and narrow-phase order within a manifold.
pub(super) fn detect(sweep: &mut Sweep, bodies: &[Body], hits: &mut Vec<Hit>) -> Result<(), Error> {
    hits.clear();
    // Limit narrow-phase mesh work even if many bodies share one surface.
    let mut remaining = 1usize << 24;
    for &(i, j) in sweep.try_candidates(bodies).ok_or(Error::InvalidBody)? {
        if bodies[i].mesh.is_some() || bodies[j].mesh.is_some() {
            let (a, b) = if bodies[i].mesh.is_some() {
                (i, j)
            } else {
                (j, i)
            };
            let mesh = bodies[a].mesh.as_ref().ok_or(Error::InvalidBody)?;
            if let Some(other) = &bodies[b].mesh {
                let (first, second) = (&bodies[a], &bodies[b]);
                if first.mesh_sweep_radius == 0. && second.mesh_sweep_radius == 0. {
                    continue;
                }
                let pairs = mesh
                    .faces()
                    .len()
                    .checked_mul(other.faces().len())
                    .ok_or(Error::InvalidBody)?;
                remaining = remaining
                    .checked_sub(pairs)
                    .and_then(|budget| {
                        budget.checked_sub(mesh.vertices().len() + other.vertices().len())
                    })
                    .ok_or(Error::InvalidBody)?;
                let contacts = mesh
                    .mesh_contacts(
                        first.frame(),
                        other,
                        second.frame(),
                        first.mesh_sweep_radius,
                        second.mesh_sweep_radius,
                    )
                    .ok_or(Error::InvalidBody)?;
                hits.extend(contacts.into_iter().map(|contact| Hit { a, b, contact }));
                continue;
            }
            remaining = remaining
                .checked_sub(mesh.faces().len() + mesh.vertices().len())
                .ok_or(Error::InvalidBody)?;
            let (shape, other) = bodies[b].primitive().ok_or(Error::InvalidBody)?;
            let contacts = mesh
                .primitive_contacts(bodies[a].frame(), shape, other)
                .ok_or(Error::InvalidBody)?;
            hits.extend(contacts.into_iter().map(|contact| Hit { a, b, contact }));
            continue;
        }
        // Cylinder, box, capsule, sphere. For two cylinders or two boxes,
        // use the lower ID first. Preserve the historic sweep order otherwise.
        let (i, j) = if bodies[j].cylinder.is_some()
            || (bodies[i].cylinder.is_none() && bodies[j].cuboid.is_some())
            || (bodies[i].radius > 0. && bodies[j].capsule.is_some())
        {
            (j, i)
        } else {
            (i, j)
        };
        let (a, b) = (&bodies[i], &bodies[j]);
        let (Some((first, fa)), Some((second, fb))) = (a.primitive(), b.primitive()) else {
            continue;
        };
        first.contacts(fa, second, fb, &mut |contact| {
            hits.push(Hit {
                a: i,
                b: j,
                contact,
            });
        });
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::Vec3;

    fn ball(position: Vec3) -> Body {
        let mut b = Body::new(1., position).unwrap();
        b.radius = 1.;
        b
    }

    fn block(position: Vec3) -> Body {
        Body::cuboid(1., position, Vec3::new(2., 2., 2.)).unwrap()
    }

    fn capsule(position: Vec3) -> Body {
        Body::capsule(1., position, 1., 1.).unwrap()
    }

    fn cylinder(position: Vec3) -> Body {
        Body::cylinder(1., position, 1., 1.).unwrap()
    }

    #[test]
    fn cylinder_dimensions_and_exclusive_shape_checks() {
        use crate::physics::System;
        for (mass, radius, height) in [(0., 1., 1.), (1., 0., 1.), (1., 1., 0.), (1., f64::MAX, 1.)]
        {
            assert!(Body::cylinder(mass, Vec3::ZERO, radius, height).is_err());
        }
        let mut world = System::default();
        let id = world.add_body(cylinder(Vec3::ZERO));
        for mut b in [ball(Vec3::X), block(Vec3::X), capsule(Vec3::X)] {
            b.cylinder = world.bodies()[id].cylinder;
            *world.body_mut(id).unwrap() = b;
            assert!(world.contacts().is_err());
            assert!(world.checkpoint().is_none());
            assert!(world.step(0.01).is_err());
            assert_eq!(world.time(), 0.);
        }
    }

    #[test]
    fn mixed_contacts_keep_shape_orientation_in_either_insertion_order() {
        let mut sweep = Sweep::default();
        let mut hits = Vec::new();
        let offset = Vec3::X * 1.75;
        for [a, b] in [
            [block(Vec3::ZERO), ball(offset)],
            [capsule(Vec3::ZERO), ball(offset)],
            [block(Vec3::ZERO), capsule(offset)],
            [cylinder(Vec3::ZERO), ball(offset)],
            [cylinder(Vec3::ZERO), block(offset)],
            [cylinder(Vec3::ZERO), capsule(offset)],
        ] {
            for bodies in [[a.clone(), b.clone()], [b, a]] {
                detect(&mut sweep, &bodies, &mut hits).unwrap();
                assert!(!hits.is_empty());
                for hit in &hits {
                    assert_eq!(bodies[hit.a].position, Vec3::ZERO);
                    assert_eq!(bodies[hit.b].position, offset);
                    assert_eq!(hit.contact.normal, Vec3::X);
                    assert_eq!(hit.contact.depth, -0.25);
                    assert_eq!(hit.contact.point_a.x, 1.);
                    assert_eq!(hit.contact.point_b.x, 0.75);
                }
            }
        }
        detect(&mut sweep, &[], &mut hits).unwrap();
        assert!(hits.is_empty());
    }

    #[test]
    fn ordered_pairs_and_box_manifold_match_direct_query() {
        let bodies = [
            ball(Vec3::ZERO),
            ball(Vec3::X),
            ball(Vec3::Y),
            block(Vec3::Z * 6.),
            block(Vec3::Z * 7.5),
            capsule(Vec3::Z * 13.),
            capsule(Vec3::Z * 15.5),
        ];
        let mut hits = Vec::new();
        detect(&mut Sweep::default(), &bodies, &mut hits).unwrap();
        let ids: Vec<_> = hits.iter().map(|h| (h.a, h.b)).collect();
        assert_eq!(
            ids,
            [
                (1, 0),
                (2, 0),
                (2, 1),
                (3, 4),
                (3, 4),
                (3, 4),
                (3, 4),
                (6, 5)
            ]
        );
        let (a, b) = (&bodies[3], &bodies[4]);
        let expected = a
            .cuboid
            .unwrap()
            .contact_cuboid(a.frame(), b.cuboid.unwrap(), b.frame());
        assert_eq!(
            hits[3..7].iter().map(|h| h.contact).collect::<Vec<_>>(),
            expected
        );
        for hit in hits {
            let delta = bodies[hit.b].position - bodies[hit.a].position;
            assert!(hit.contact.normal.dot(delta) > 0.);
        }
    }
}
