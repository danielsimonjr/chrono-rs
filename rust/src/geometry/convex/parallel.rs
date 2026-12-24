//! For parallel axes the translation needed to separate a pair is the
//! distance to the boundary of a cylinder (with rounded rims for a capsule).
use super::{Capsule, Contact, Cylinder, Frame, Vec3, EDGE_RADIUS, EPS};

pub(super) fn cylinders(
    a: Cylinder,
    fa: Frame,
    b: Cylinder,
    fb: Frame,
    separation: f64,
) -> Vec<Contact> {
    contacts(a, fa, [b.radius(), b.height() * 0.5], fb, false, separation)
}

pub(super) fn capsule(
    a: Cylinder,
    fa: Frame,
    b: Capsule,
    fb: Frame,
    separation: f64,
) -> Vec<Contact> {
    contacts(a, fa, [b.radius(), b.height() * 0.5], fb, true, separation)
}

// Orient an unoriented line consistently when one cylinder is flipped.
fn sign(v: Vec3) -> f64 {
    if v.x.abs() >= v.y.abs().max(v.z.abs()) {
        v.x.signum()
    } else if v.y.abs() >= v.z.abs() {
        v.y.signum()
    } else {
        v.z.signum()
    }
}

fn tangent(axis: Vec3) -> Vec3 {
    let basis = if axis.x.abs() < 0.8 { Vec3::X } else { Vec3::Y };
    axis.cross(basis.cross(axis)).normalized()
}

fn contacts(
    a: Cylinder,
    fa: Frame,
    [rb, hb]: [f64; 2],
    fb: Frame,
    rounded: bool,
    separation: f64,
) -> Vec<Contact> {
    let (ra, ha) = (a.radius(), a.height() * 0.5);
    let u = fa.rotation.rotate(Vec3::Z);
    let v = fb.rotation.rotate(Vec3::Z);
    let axis = (u + v * u.dot(v).signum()).normalized();
    let axis = axis * sign(axis);
    let delta = fb.position - fa.position;
    let z = delta.dot(axis);
    let lateral = axis.cross(delta.cross(axis));
    let d = lateral.norm();
    // For a capsule, first sweep the cylinder along the capsule spine.
    // Its spherical radius offsets the resulting side, cap and rim.
    let axial = z.abs() - (ha + hb);
    let radial = d - if rounded { ra } else { ra + rb };
    let mut hits = Vec::new();
    let offset = if rounded { rb } else { 0. };
    if !d.is_finite()
        || !z.is_finite()
        || axial - offset >= separation - EPS * ha.max(hb).max(offset)
        || radial - offset >= separation - EPS * ra.max(rb)
    {
        return hits;
    }

    // Direction is arbitrary on the symmetry axis or midplane. Break ties
    // using the other displacement so swapping the bodies reverses the normal.
    let face = axis
        * if z.abs() > EPS * d {
            z.signum()
        } else {
            sign(delta)
        };
    let side = if d > EPS * z.abs() {
        lateral / d
    } else {
        tangent(axis) * sign(delta)
    };
    let reduced = |r: f64| r.min(rb) / (1. + r.min(rb) / r.max(rb));
    let mut emit = |p: Vec3, normal: Vec3, depth: f64, effective_radius: f64| {
        let point_a = fa.position + p;
        let point_b = fa.position + (p + normal * depth);
        if depth.is_finite()
            && point_a.is_finite()
            && point_b.is_finite()
            && hits.iter().all(|c: &Contact| c.point_a != point_a)
        {
            hits.push(Contact {
                point_a,
                point_b,
                normal,
                depth,
                effective_radius,
            });
        }
    };
    if axial > 0. && radial > 0. {
        // Rim against a spherical cap, or against the rim across a gap.
        let distance = crate::math::hypot(axial, radial);
        if distance - offset < separation - EPS * rb {
            let normal = side * (radial / distance) + face * (axial / distance);
            emit(
                side * ra + face * ha,
                normal,
                distance - offset,
                reduced(EDGE_RADIUS),
            );
        }
    } else if radial > axial + EPS * radial.abs().max(axial.abs()) {
        // The common generators run over the overlap of the two axial spans.
        let hi = ha.min(z + hb);
        let lo = (-ha).max(z - hb);
        emit(side * ra + axis * hi, side, radial - offset, reduced(ra));
        if hi - lo > EPS * ha.min(hb) {
            emit(side * ra + axis * lo, side, radial - offset, reduced(ra));
        }
    } else if rounded {
        emit(lateral + face * ha, face, axial - rb, rb);
    } else {
        for point in footprint(axis, lateral, d, ra, rb) {
            emit(point + face * ha, face, axial, EDGE_RADIUS);
        }
    }
    hits
}

// Balance two pairs about the midpoint of the overlap along the center line.
fn footprint(axis: Vec3, lateral: Vec3, d: f64, ra: f64, rb: f64) -> [Vec3; 4] {
    let r = ra.min(rb);
    if d <= (ra - rb).abs() || d <= f64::EPSILON.sqrt() * r {
        // A contained disk or nearly coincident centers have no preferred
        // azimuth. Use a basis unaffected by spin or tiny lateral perturbations.
        let (center, radius) = if d <= (ra - rb).abs() {
            (if ra < rb { Vec3::ZERO } else { lateral }, r)
        } else {
            (lateral * 0.5, r - d * 0.5)
        };
        let x = tangent(axis) * radius;
        let y = axis.cross(x);
        return [center - x, center + x, center - y, center + y];
    }
    let n = lateral / d;
    let lo = d - rb;
    let hi = ra;
    let mid = lo.midpoint(hi);
    let half_chord = |radius: f64, x: f64| {
        let t = (x.abs() / radius).min(1.);
        radius * ((1. - t) * (1. + t)).sqrt()
    };
    let y = axis.cross(n) * half_chord(ra, mid).min(half_chord(rb, d - mid));
    [n * lo, n * hi, n * mid - y, n * mid + y]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::Quat;
    use std::f64::consts::PI;

    fn at(x: f64, z: f64) -> Frame {
        Frame::new(Vec3::new(x, 0., z), Quat::IDENTITY)
    }

    fn near(a: Vec3, b: Vec3) {
        assert!((a - b).norm() < 1e-11, "{a:?} vs {b:?}");
    }

    fn check(hit: Contact, n: Vec3, depth: f64, radius: f64) {
        near(hit.normal, n);
        assert!((hit.depth - depth).abs() < 1e-11);
        assert!((hit.effective_radius - radius).abs() < 1e-11);
        near(hit.point_b - hit.point_a, n * depth);
    }

    fn on_cylinder(c: Cylinder, f: Frame, p: Vec3) {
        let local = f.inverse_transform_point(p);
        let side = crate::math::hypot(local.x, local.y) - c.radius();
        let cap = local.z.abs() - c.height() * 0.5;
        assert!(side.max(cap).abs() < 1e-11, "{local:?}");
    }

    #[test]
    fn antiparallel_barrels_and_cap_lenses_reverse_on_swap() {
        let a = Cylinder::new(1., 2.).unwrap();
        let b = Cylinder::new(0.5, 1.).unwrap();
        let q = Quat::from_axis_angle(Vec3::new(1., -2., 3.), 0.86);
        let fa = Frame::new(Vec3::new(-2., 4., 10.), q);
        let flipped = q * Quat::from_axis_angle(Vec3::X, PI);
        for (x, z, n, depth, radius, count) in [
            (1.25, 0.75, Vec3::X, -0.25, 1. / 3., 2),
            (1., -1.25, -Vec3::Z, -0.25, EDGE_RADIUS, 4),
            (0.25, 1.125, Vec3::Z, -0.375, EDGE_RADIUS, 4),
        ] {
            let fb = Frame::new(fa.transform_point(Vec3::new(x, 0., z)), flipped);
            let hits = cylinders(a, fa, b, fb, 0.);
            let reverse = cylinders(b, fb, a, fa, 0.);
            assert_eq!(hits.len(), count);
            assert_eq!(reverse.len(), count);
            for hit in hits {
                check(hit, q.rotate(n), depth, radius);
                on_cylinder(a, fa, hit.point_a);
                on_cylinder(b, fb, hit.point_b);
                let rev = reverse
                    .iter()
                    .find(|r| (r.point_a - hit.point_b).norm() < 1e-11)
                    .unwrap();
                near(rev.point_b, hit.point_a);
                check(*rev, -hit.normal, depth, radius);
            }
        }
    }

    #[test]
    fn coaxial_cap_pairs_are_balanced_and_stable_under_spin_and_tiny_offsets() {
        let a = Cylinder::new(1., 2.).unwrap();
        let hits = cylinders(a, Frame::IDENTITY, a, at(0., 1.75), 0.);
        assert_eq!(hits.len(), 4);
        for offset in [Vec3::X, Vec3::Y, -Vec3::Y] {
            let fb = Frame::new(
                Vec3::Z * 1.75 + offset * 1e-12,
                Quat::from_axis_angle(Vec3::Z, 1.),
            );
            let moved = cylinders(a, Frame::IDENTITY, a, fb, 0.);
            assert_eq!(moved.len(), 4);
            for (i, pair) in moved.as_chunks::<2>().0.iter().enumerate() {
                near(
                    pair[0].point_a + pair[1].point_a,
                    Vec3::Z * 2. + offset * 1e-12,
                );
                near(pair[0].point_a, hits[2 * i].point_a);
                near(pair[1].point_a, hits[2 * i + 1].point_a);
                assert!((pair[1].point_a - pair[0].point_a).norm() > 1.99);
            }
        }
    }

    #[test]
    fn capsule_spine_overlap_and_hemisphere_witnesses() {
        let a = Cylinder::new(1., 2.).unwrap();
        let b = Capsule::new(0.625, 1.).unwrap();
        let side = capsule(a, Frame::IDENTITY, b, at(1.5, 0.75), 0.);
        assert_eq!(side.len(), 2);
        for (hit, z) in side.into_iter().zip([1., 0.25]) {
            check(hit, Vec3::X, -0.125, 5. / 13.);
            near(hit.point_a, Vec3::new(1., 0., z));
        }
        let edge = 0.625 * EDGE_RADIUS / (0.625 + EDGE_RADIUS);
        for (x, z, n, depth, radius) in [
            (0.4, -2., -Vec3::Z, -0.125, 0.625),
            (1.3, 1.9, Vec3::new(0.6, 0., 0.8), -0.125, edge),
            (0., 1., Vec3::Z, -1.125, 0.625),
            (1.5, 1.5, Vec3::X, -0.125, 5. / 13.),
        ] {
            let fb = at(x, z);
            let hits = capsule(a, Frame::IDENTITY, b, fb, 0.);
            assert_eq!(hits.len(), 1);
            let hit = hits[0];
            check(hit, n, depth, radius);
            on_cylinder(a, Frame::IDENTITY, hit.point_a);
            let local = fb.inverse_transform_point(hit.point_b);
            near(local - Vec3::Z * local.z.clamp(-0.5, 0.5), -n * b.radius());
        }
    }

    #[test]
    fn zero_spine_matches_a_sphere_including_embedded_centers() {
        let a = Cylinder::new(1., 2.).unwrap();
        let b = Capsule::new(0.5, 0.).unwrap();
        for fb in [at(0., 0.), at(0.6, 0.1), at(0.25, 1.25), at(1.25, -1.25)] {
            let sphere = a
                .contact_sphere(Frame::IDENTITY, fb.position, b.radius(), 0.)
                .unwrap();
            let hits = capsule(a, Frame::IDENTITY, b, fb, 0.);
            assert_eq!(hits.len(), 1);
            check(
                hits[0],
                sphere.normal,
                sphere.depth,
                sphere.effective_radius,
            );
            near(hits[0].point_a, sphere.point_a);
        }
    }

    #[test]
    fn equal_escape_distances_prefer_caps_at_different_scales() {
        let q = Quat::from_axis_angle(Vec3::new(-2., 3., 1.), 0.61);
        let fa = Frame::new(Vec3::ZERO, q);
        for scale in [1e-120, 1., 1e120] {
            let c = Cylinder::new(scale, 2. * scale).unwrap();
            let b = Capsule::new(0.5 * scale, scale).unwrap();
            let frame = |x, z| Frame::new(q.rotate(Vec3::new(x, 0., z) * scale), q);
            assert!(cylinders(c, fa, c, frame(2., 1.5), 0.).is_empty());
            assert!(capsule(c, fa, b, frame(1.3, 1.9), 0.).is_empty());
            // Half a radius of overlap in each direction. Tiny projection
            // differences should not switch a face patch to a pair of points.
            let hits = cylinders(c, fa, c, frame(1.5, 1.5), 0.);
            assert_eq!(hits.len(), 4);
            for hit in hits {
                near(hit.normal, q.rotate(Vec3::Z));
                near((hit.point_b - hit.point_a) / scale, hit.normal * -0.5);
                assert!((hit.depth / scale + 0.5).abs() < 1e-12);
            }
        }
    }

    #[test]
    fn tangency_and_near_rim_misses_have_no_contacts() {
        let a = Cylinder::new(1., 2.).unwrap();
        let b = Capsule::new(0.625, 1.).unwrap();
        for fb in [at(2., 0.), at(0., -2.), at(2., 2.)] {
            assert!(cylinders(a, Frame::IDENTITY, a, fb, 0.).is_empty());
        }
        for fb in [at(1.625, 0.), at(0., -2.125), at(1.375, 2.), at(1.4, 2.)] {
            assert!(capsule(a, Frame::IDENTITY, b, fb, 0.).is_empty());
        }
    }
}
