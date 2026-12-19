//! Build oblique pairs with known separating planes, and test containment
//! independently of the collision solver using inscribed spheres.
use chrono_rs::{
    geometry::{Capsule, Contact, Cuboid, Cylinder},
    math::{Frame, Quat, Vec3},
};

const RADIUS: f64 = 0.4;
const HALF: f64 = 1.3;

#[derive(Clone, Copy, Debug)]
enum Partner {
    Disk,
    Capsule,
    Box,
}

impl Partner {
    fn support(self, axis: Vec3) -> Vec3 {
        let z = Vec3::Z * (HALF * axis.z.signum());
        match self {
            Self::Disk => Vec3::new(axis.x, axis.y, 0.).normalized() * RADIUS + z,
            Self::Capsule => axis * RADIUS + z,
            Self::Box => Vec3::new(RADIUS * axis.x.signum(), 0.6 * axis.y.signum(), z.z),
        }
    }

    fn contacts(self, c: Cylinder, a: Frame, b: Frame) -> Vec<Contact> {
        match self {
            Self::Disk => c.contact_cylinder(a, Cylinder::new(RADIUS, 2. * HALF).unwrap(), b),
            Self::Capsule => c.contact_capsule(a, Capsule::new(RADIUS, 2. * HALF).unwrap(), b),
            Self::Box => c.contact_cuboid(
                a,
                Cuboid::new(Vec3::new(2. * RADIUS, 1.2, 2. * HALF)).unwrap(),
                b,
            ),
        }
    }
}

fn check_witnesses(c: Cylinder, a: Frame, part: Partner, b: Frame, hit: &Contact) {
    let n = hit.normal;
    assert!((n.norm() - 1.).abs() < 1e-9 && hit.depth < 0.);
    assert!((hit.point_b - hit.point_a - n * hit.depth).norm() < 1e-8);
    let local = a.rotation.conjugate().rotate(n);
    let support = c.radius() * local.x.hypot(local.y) + 0.5 * c.height() * local.z.abs();
    let other = b.rotation.conjugate().rotate(-n);
    assert!(
        ((hit.point_a - a.position).dot(n) - support).abs() < 1e-6,
        "{hit:?}"
    );
    assert!(
        ((hit.point_b - b.position).dot(-n) - part.support(other).dot(other)).abs() < 1e-6,
        "{hit:?}"
    );
}

#[test]
fn oblique_contacts_straddle_the_tangent_plane() {
    let c = Cylinder::new(0.5, 3.).unwrap();
    for i in 1..=32 {
        let t = i as f64;
        let axis = Vec3::new(t.cos(), (2. * t).sin(), (0.5 * t).cos()).normalized();
        let a = Frame::new(Vec3::new(2., -1., 3.), Quat::from_axis_angle(axis, t));
        let q = Quat::from_axis_angle(Vec3::new(1., 2., -3.).normalized(), 0.14 * t);
        let n = Vec3::new((3. * t).cos(), t.sin(), 0.4 * t.cos()).normalized();
        let m = q.conjugate().rotate(n);
        let rim = Vec3::new(n.x, n.y, 0.).normalized() * c.radius()
            + Vec3::Z * (0.5 * c.height() * n.z.signum());
        for part in [Partner::Disk, Partner::Capsule, Partner::Box] {
            // At zero gap the two exposed points coincide. Increasing the
            // separation along n then puts the entire shapes on opposite sides.
            let offset = rim - q.rotate(part.support(-m));
            for gap in [1e-5, 0., -1e-7, -1e-4] {
                let b = Frame::new(a.transform_point(offset + n * gap), a.rotation * q);
                let hits = part.contacts(c, a, b);
                if gap >= 0. {
                    assert!(hits.is_empty(), "case {i} {part:?} gap {gap} {hits:?}");
                } else {
                    assert!(!hits.is_empty(), "case {i} {part:?} gap {gap}");
                    for hit in hits {
                        check_witnesses(c, a, part, b, &hit);
                        assert!(hit.depth >= gap - 1e-8, "{hit:?}");
                    }
                }
            }
            // Both shapes contain balls around their centers. Separating
            // the solids must separate those balls even at large tilts.
            let b = Frame::new(a.transform_point(0.2 * n), a.rotation * q);
            let hits = part.contacts(c, a, b);
            assert!(!hits.is_empty(), "embedded case {i} {part:?}");
            for hit in hits {
                check_witnesses(c, a, part, b, &hit);
                assert!(-hit.depth >= c.radius() + RADIUS - 0.2 - 1e-6);
            }
        }
    }
}
