use super::*;
use crate::math::Quat;
use std::f64::consts::{FRAC_PI_2, FRAC_PI_4};

fn pose(p: Vec3) -> Frame {
    Frame::new(p, Quat::IDENTITY)
}

fn close(a: Vec3, b: Vec3) {
    assert!((a - b).norm() < 1e-9, "{a:?} vs {b:?}");
}

fn check(hit: Contact) {
    assert!(hit.depth < 0. && hit.effective_radius > 0.);
    assert!((hit.normal.norm() - 1.).abs() < 1e-10);
    close(hit.point_b - hit.point_a, hit.normal * hit.depth);
}

fn on_cylinder(p: Vec3, c: Cylinder) {
    let radial = crate::math::hypot(p.x, p.y) - c.radius();
    let axial = p.z.abs() - c.height() * 0.5;
    assert!(radial.max(axial).abs() < 1e-9, "{p:?} off {c:?}");
}

#[test]
fn aligned_box_wall_cap_and_containment() {
    let c = Cylinder::new(1., 4.).unwrap();
    let b = Cuboid::new(Vec3::new(2., 2., 2.)).unwrap();
    let hits = |p| c.contact_cuboid(Frame::IDENTITY, b, pose(p));
    let wall = hits(Vec3::X * 1.75);
    assert_eq!(wall.len(), 2);
    for hit in wall {
        check(hit);
        assert_eq!(hit.depth, -0.25);
        assert_eq!(hit.normal, Vec3::X);
        assert_eq!(hit.point_a.x, 1.);
        assert_eq!(hit.point_b.x, 0.75);
        assert_eq!(hit.point_a.z.abs(), 1.);
    }
    let cap = hits(Vec3::Z * 2.5);
    assert_eq!(cap.len(), 4);
    for hit in cap {
        check(hit);
        assert_eq!(hit.normal, Vec3::Z);
        assert_eq!(hit.depth, -0.5);
    }
    assert!(hits(Vec3::Z * 3.).is_empty());
    assert!(hits(Vec3::X * 2.).is_empty());
    assert!(hits(Vec3::new(1.6, 1.8, 0.)).is_empty());
    let corner = hits(Vec3::new(1.5, 1.5, 0.));
    assert_eq!(corner.len(), 2);
    close(corner[0].normal, (Vec3::X + Vec3::Y).normalized());
    for hit in hits(Vec3::ZERO) {
        check(hit);
        assert_eq!(hit.depth, -2.);
    }
}

#[test]
fn clipped_disk_and_vertical_side_manifolds_after_common_rotation() {
    let c = Cylinder::new(1., 2.).unwrap();
    let b = Cuboid::new(Vec3::new(1., 2., 2.)).unwrap();
    let a = Frame::new(
        Vec3::new(5., 3., -7.),
        Quat::from_axis_angle(Vec3::Y, FRAC_PI_2),
    );
    let other = pose(a.position + Vec3::new(1.4, 1.6, -1.2));
    let hits = c.contact_cuboid(a, b, other);
    assert!((3..=4).contains(&hits.len()));
    for hit in hits {
        check(hit);
        close(hit.normal, Vec3::X);
        assert!((hit.depth + 0.1).abs() < 1e-12);
        on_cylinder(a.inverse_transform_point(hit.point_a), c);
        let p = other.inverse_transform_point(hit.point_b);
        assert!((p.x + 0.5).abs() < 1e-12 && p.y.abs() <= 1. + 1e-12 && p.z.abs() <= 1. + 1e-12);
    }
    let common = Frame::new(
        Vec3::new(3., 1., -2.),
        Quat::from_axis_angle(Vec3::Y, FRAC_PI_4),
    );
    let hits = c.contact_cuboid(common, b, common * pose(1.4 * Vec3::X));
    assert_eq!(hits.len(), 2);
    close(hits[0].normal, common.rotation.rotate(Vec3::X));
}

#[test]
fn skew_barrels_and_orthogonal_cap() {
    let c = Cylinder::new(1., 3.).unwrap();
    let other = Cylinder::new(0.5, 2.).unwrap();
    let b = |v| Frame::new(v, Quat::from_axis_angle(Vec3::Y, 0.62));
    for y in [1.5, 1.500001, 40.] {
        assert!(c
            .contact_cylinder(Frame::IDENTITY, other, b(y * Vec3::Y))
            .is_empty());
    }
    let hits = c.contact_cylinder(Frame::IDENTITY, other, b(1.25 * Vec3::Y));
    assert!(!hits.is_empty());
    for hit in hits {
        check(hit);
        close(hit.normal, Vec3::Y);
        assert!((hit.depth + 0.25).abs() < 1e-10);
        on_cylinder(hit.point_a, c);
        on_cylinder(
            b(1.25 * Vec3::Y).inverse_transform_point(hit.point_b),
            other,
        );
    }
    let fb = Frame::new(1.9 * Vec3::Z, Quat::from_axis_angle(Vec3::Y, FRAC_PI_2));
    let hits = c.contact_cylinder(Frame::IDENTITY, other, fb);
    assert!(!hits.is_empty());
    for hit in hits {
        check(hit);
        close(hit.normal, Vec3::Z);
        assert!((hit.depth + 0.1).abs() < 1e-10);
    }
}

#[test]
fn prescribed_rim_contacts_keep_both_witnesses_across_scales() {
    // Place a rim against a second rim, the center of a box face or a
    // capsule cap. Advance B along -normal to a shallow penetration.
    let n = Vec3::new(1., -3., 2.).normalized();
    let q = Quat::from_axis_angle(Vec3::Y, -0.43);
    let box_rotation = Quat::from_axis_angle(Vec3::Z.cross(n).normalized(), n.z.acos());
    let m = q.conjugate().rotate(n);
    let rim = |v: Vec3| Vec3::new(v.x, v.y, 0.).normalized() + v.z.signum() * Vec3::Z;
    let pa = rim(n);
    for scale in [1e-120, 1., 1e120] {
        let c = Cylinder::new(scale, 2. * scale).unwrap();
        let box_shape = Cuboid::new(Vec3::new(2., 2., 2.) * scale).unwrap();
        let capsule = Capsule::new(0.5 * scale, 2. * scale).unwrap();
        for (i, (rot, support)) in [(q, rim(m)), (box_rotation, Vec3::Z), (q, 0.5 * m + Vec3::Z)]
            .into_iter()
            .enumerate()
        {
            let query = |depth: f64| {
                let b = Frame::new((pa + rot.rotate(support) - depth * n) * scale, rot);
                match i {
                    0 => c.contact_cylinder(Frame::IDENTITY, c, b),
                    1 => c.contact_cuboid(Frame::IDENTITY, box_shape, b),
                    _ => c.contact_capsule(Frame::IDENTITY, capsule, b),
                }
            };
            assert!(query(0.).is_empty(), "tangency {i} at {scale}");
            assert!(query(-0.02).is_empty());
            for depth in [0.001, 1e-7] {
                let hits = query(depth);
                assert!(!hits.is_empty(), "pair {i}, scale {scale}, depth {depth}");
                for hit in hits {
                    assert!(
                        (hit.depth / scale + depth).abs() < 1e-10,
                        "pair {i}, expected {depth}, {hit:?}"
                    );
                    assert!((hit.normal - n).norm() < 2e-6, "{hit:?}");
                    assert!((hit.point_a / scale - pa).norm() < 2e-6);
                    close(
                        (hit.point_b - hit.point_a) / scale,
                        (hit.depth / scale) * hit.normal,
                    );
                }
            }
        }
    }
}

#[test]
fn deeply_embedded_almost_coaxial_barrels_and_rims() {
    let a = Cylinder::new(0.5, 3.).unwrap();
    let b = Cylinder::new(0.4, 2.6).unwrap();
    let capsule = Capsule::new(0.4, 2.6).unwrap();
    for angle in [1e-4, 1e-8, 1e-12] {
        let rotation = Quat::from_axis_angle(Vec3::Y, angle);
        let skew = Frame::new(Vec3::Y * 0.001, rotation);
        for hits in [
            a.contact_cylinder(Frame::IDENTITY, b, skew),
            a.contact_capsule(Frame::IDENTITY, capsule, skew),
        ] {
            assert_eq!(hits.len(), 1);
            check(hits[0]);
            close(hits[0].normal, Vec3::Y);
            assert!((hits[0].depth + 0.899).abs() < 1e-11);
        }
        // The common perpendicular now misses both finite axes. B's lower
        // end touches A's side on separating the bodies along +X.
        let tilted = Frame::new(Vec3::X * 0.001, rotation);
        for (hits, radial) in [
            (
                a.contact_cylinder(Frame::IDENTITY, b, tilted),
                0.4 * angle.cos(),
            ),
            (a.contact_capsule(Frame::IDENTITY, capsule, tilted), 0.4),
        ] {
            assert_eq!(hits.len(), 1);
            let hit = hits[0];
            check(hit);
            close(hit.normal, Vec3::X);
            let penetration = 0.499 + 1.3 * angle.sin() + radial;
            assert!((hit.depth + penetration).abs() < 1e-10, "{hit:?}");
        }
    }
}

#[test]
fn sliver_facets_do_not_grow_the_horizon_on_pair_reversal() {
    let a = Cylinder::new(0.5, 3.).unwrap();
    let b = Cylinder::new(0.4, 2.6).unwrap();
    let fa = Frame::new(
        Vec3::new(2., -1., 3.),
        Quat::new(
            0.6100201581943567,
            -0.41318394401952996,
            0.4151049943429975,
            -0.533706172601084,
        ),
    );
    let fb = Frame::new(
        Vec3::new(2.129162002740216, -1.1938040870643758, 2.9177967887880905),
        Quat::new(
            0.6006494339535076,
            -0.38441964570459547,
            0.4489472316601738,
            -0.5384126453495968,
        ),
    );
    let hit = a.contact_cylinder(fa, b, fb)[0];
    let reverse = b.contact_cylinder(fb, a, fa)[0];
    check(hit);
    on_cylinder(fa.inverse_transform_point(hit.point_a), a);
    on_cylinder(fb.inverse_transform_point(hit.point_b), b);
    assert_eq!(hit.normal, -reverse.normal);
    assert_eq!(hit.depth, reverse.depth);
    assert_eq!(hit.point_a, reverse.point_b);
    assert_eq!(hit.point_b, reverse.point_a);
}

// Repeatable numbers in [0, 1).
struct Sampler(u64);

impl Sampler {
    fn unit(&mut self) -> f64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        (self.0 >> 11) as f64 / (1u64 << 53) as f64
    }

    fn vector(&mut self) -> Vec3 {
        Vec3::new(self.unit(), self.unit(), self.unit()) * 2. - Vec3::new(1., 1., 1.)
    }

    fn rotation(&mut self) -> Quat {
        let v = self.vector();
        Quat::new(v.x, v.y, v.z, self.unit() + 0.1).normalized()
    }
}

#[test]
fn a_barrel_on_a_cap_gives_the_cap_normal_in_every_pose() {
    // The flat faces of the pair give coplanar support points at equal
    // distances, so rounding decides the order of the search. Each shift along
    // a symmetry axis changes the rounding.
    let mut random = Sampler(0x9E37_79B9_7F4A_7C15);
    let cap = Cylinder::new(1., 3.).unwrap();
    let barrel = Cylinder::new(0.5, 2.).unwrap();
    let mut wrong = 0;
    for i in 0..8000 {
        let axis = if i % 2 == 0 { Vec3::X } else { Vec3::Y };
        let angle = if i % 4 < 2 { FRAC_PI_2 } else { -FRAC_PI_2 };
        let normal = if i % 8 < 4 { Vec3::Z } else { -Vec3::Z };
        let along = if i % 16 < 8 { Vec3::X } else { Vec3::Y };
        let shift = along * (1.5 * random.unit() - 0.75);
        let fb = Frame::new(shift + 1.9 * normal, Quat::from_axis_angle(axis, angle));
        // The pair moves as one body. A turn by 0 keeps the exact symmetry.
        let common = Frame::new(
            2. * random.vector(),
            Quat::from_axis_angle(random.vector().normalized(), 7. * random.unit()),
        );
        for pose in [Frame::IDENTITY, common] {
            let (a, b) = (pose, pose * fb);
            let hits = cap.contact_cylinder(a, barrel, b);
            assert_eq!(hits.len(), 1);
            let hit = hits[0];
            check(hit);
            on_cylinder(a.inverse_transform_point(hit.point_a), cap);
            on_cylinder(b.inverse_transform_point(hit.point_b), barrel);
            let turned = (hit.normal - pose.rotation.rotate(normal)).norm();
            wrong += usize::from(turned >= 1e-9 || (hit.depth + 0.1).abs() >= 1e-9);
        }
    }
    assert_eq!(wrong, 0, "poses with a wrong normal or depth");
}

#[test]
fn the_depth_is_the_least_support_distance_of_random_pairs() {
    let mut random = Sampler(0x2545_F491_4F6C_DD1D);
    for i in 0..6000 {
        let c = Cylinder::new(0.3 + random.unit(), 0.3 + 2. * random.unit()).unwrap();
        let (r, l) = (0.3 + random.unit(), 0.3 + 2. * random.unit());
        let tube = Cylinder::new(r, l).unwrap();
        let capsule = Capsule::new(r, l).unwrap();
        let size = Vec3::new(r, l, 0.3 + random.unit());
        let block = Cuboid::new(size).unwrap();
        // Quarter turns give flat faces and parallel edges.
        let mut turn = || (3. * random.unit()).floor() * FRAC_PI_2;
        let square =
            Quat::from_axis_angle(Vec3::X, turn()) * Quat::from_axis_angle(Vec3::Y, turn());
        let q = match i / 3 % 3 {
            0 => square,
            1 => Quat::from_axis_angle(Vec3::Y, 1e-3 * random.unit()) * square,
            _ => random.rotation(),
        };
        let extent = |n: Vec3| {
            let m = q.conjugate().rotate(n);
            c.radius() * crate::math::hypot(n.x, n.y)
                + 0.5 * c.height() * n.z.abs()
                + match i % 3 {
                    0 => r * crate::math::hypot(m.x, m.y) + 0.5 * l * m.z.abs(),
                    1 => r + 0.5 * l * m.z.abs(),
                    _ => 0.5 * (size.x * m.x.abs() + size.y * m.y.abs() + size.z * m.z.abs()),
                }
        };
        // Penetrate along a coordinate axis with a lateral shift, or anywhere.
        let n = if random.unit() < 0.5 {
            [Vec3::X, -Vec3::Y, Vec3::Z, -Vec3::Z][(4. * random.unit()) as usize]
        } else {
            random.vector().normalized()
        };
        let lateral = random.vector();
        let position = n * (extent(n) - 10f64.powf(-5. * random.unit()))
            + (lateral - n * lateral.dot(n)) * (0.5 * (2. * random.unit()).floor());
        let distance = |n: Vec3| extent(n) - position.dot(n);
        let b = Frame::new(position, q);
        let hits = match i % 3 {
            0 => c.contact_cylinder(Frame::IDENTITY, tube, b),
            1 => c.contact_capsule(Frame::IDENTITY, capsule, b),
            _ => c.contact_cuboid(Frame::IDENTITY, block, b),
        };
        for hit in hits {
            check(hit);
            let error = distance(hit.normal) + hit.depth;
            assert!(error.abs() < 1e-9, "pair {i}: {error:e} at {hit:?}");
            for _ in 0..100 {
                let far = random.vector().normalized();
                let near = (hit.normal + 0.1 * far).normalized();
                for n in [far, near] {
                    assert!(distance(n) > -hit.depth - 1e-9, "pair {i}: {n:?}, {hit:?}");
                }
            }
        }
    }
}
