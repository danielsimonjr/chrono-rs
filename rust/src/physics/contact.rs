//! Shared collision detection for the rigid-body contact models.

use super::Body;
use crate::broadphase::Sweep;
use crate::geometry::{sphere_sphere, Contact, Sphere};

/// Body IDs are ordered to match the witness points and A-to-B normal.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Hit {
    pub a: usize,
    pub b: usize,
    pub contact: Contact,
}

/// Preserve sweep order between pairs and narrow-phase order within a manifold.
pub(super) fn detect(sweep: &mut Sweep, bodies: &[Body], hits: &mut Vec<Hit>) {
    hits.clear();
    for &(i, j) in sweep.candidates(bodies) {
        // Cuboids precede capsules and spheres. Box pairs use the lower ID
        // first, while equal sphere or capsule pairs retain sweep orientation.
        let (i, j) = if bodies[j].cuboid.is_some()
            || (bodies[i].radius > 0. && bodies[j].capsule.is_some())
        {
            (j, i)
        } else {
            (i, j)
        };
        let (a, b) = (&bodies[i], &bodies[j]);
        let hit = |contact| Hit {
            a: i,
            b: j,
            contact,
        };
        match (a.cuboid, b.cuboid, a.capsule, b.capsule) {
            (Some(first), _, _, Some(second)) => hits.extend(
                first
                    .contact_capsule(a.frame(), second, b.frame())
                    .into_iter()
                    .map(hit),
            ),
            (_, _, Some(first), Some(second)) => hits.extend(
                first
                    .contact_capsule(a.frame(), second, b.frame())
                    .into_iter()
                    .map(hit),
            ),
            (_, _, Some(first), None) => hits.extend(
                first
                    .contact_sphere(a.frame(), b.position, b.radius, 0.)
                    .map(hit),
            ),
            (Some(first), Some(second), _, _) => hits.extend(
                first
                    .contact_cuboid(a.frame(), second, b.frame())
                    .into_iter()
                    .map(hit),
            ),
            (Some(shape), None, _, _) => hits.extend(
                Sphere::new(b.radius)
                    .and_then(|s| shape.contact_sphere(a.frame(), b.position, s, 0.))
                    .map(hit),
            ),
            _ => {
                hits.extend(sphere_sphere(a.position, a.radius, b.position, b.radius, 0.).map(hit))
            }
        }
    }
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

    #[test]
    fn mixed_contacts_keep_shape_orientation_in_either_insertion_order() {
        let mut sweep = Sweep::default();
        let mut hits = Vec::new();
        let offset = Vec3::X * 1.75;
        for [a, b] in [
            [block(Vec3::ZERO), ball(offset)],
            [capsule(Vec3::ZERO), ball(offset)],
            [block(Vec3::ZERO), capsule(offset)],
        ] {
            for bodies in [[a.clone(), b.clone()], [b, a]] {
                detect(&mut sweep, &bodies, &mut hits);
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
        detect(&mut sweep, &[], &mut hits);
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
        detect(&mut Sweep::default(), &bodies, &mut hits);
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
