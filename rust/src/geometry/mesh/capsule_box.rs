//! Scalar port of Chrono's cbtCapsuleBoxCollisionAlgorithm and the slab
//! intersection in ChCollisionUtilsBullet.cpp. The capsule is always A.
use crate::geometry::scalar::{Transform, V};
use crate::geometry::ScalarContact;
use crate::math::Frame;

const PARALLEL: f32 = 1e-5;

// Clip a surface segment against the three pairs of box faces. Return
// parameters along the segment, also used to sample the capsule axis.
fn clip(center: V, axis: V, half: V, length: f32) -> Option<[f32; 2]> {
    let mut lo = -1e18_f32;
    let mut hi = 1e18_f32;
    for (c, a, h) in [
        (center.0, axis.0, half.0),
        (center.1, axis.1, half.1),
        (center.2, axis.2, half.2),
    ] {
        if a.abs() < PARALLEL {
            if c.abs() > h {
                return None;
            }
        } else {
            let t1 = (-h - c) / a;
            let t2 = (h - c) / a;
            lo = lo.max(t1.min(t2));
            hi = hi.min(t1.max(t2));
            if lo > hi {
                return None;
            }
        }
    }
    (lo <= length && hi >= -length).then_some([lo.max(-length), hi.min(length)])
}

pub(super) fn detect(
    [capsule, cuboid]: [Frame; 2],
    half_height: f32,
    box_core: V,
    [radius, margin]: [f32; 2],
) -> Option<Vec<ScalarContact>> {
    let capsule = Transform::new(capsule)?;
    let cuboid = Transform::new(cuboid)?;
    let half = box_core + V(margin, margin, margin);
    // cbtTransform::inverseTimes subtracts origins before rotating. Only
    // the local Z column of the capsule's relative orientation is needed.
    let center = cuboid.inverse_rotate(capsule.origin - cuboid.origin);
    let [x, y, z] = capsule.rows;
    let axis = cuboid.inverse_rotate(V(x.2, y.2, z.2));
    if !center.widened().is_finite() || !half.widened().is_finite() {
        return None;
    }

    // Two caps and up to two intersections on each of six segments.
    let mut params = [0.; 14];
    params[0] = -half_height;
    params[1] = half_height;
    let mut count = 2;
    for (normal, component) in [
        (V(1., 0., 0.), axis.0),
        (V(0., 1., 0.), axis.1),
        (V(0., 0., 1.), axis.2),
    ] {
        // Chrono skips only the positive parallel direction and uses
        // the unnormalized double cross product even for oblique axes.
        if (component - 1.).abs() < PARALLEL {
            continue;
        }
        let offset = normal.cross(axis).cross(axis) * radius;
        for origin in [center + offset, center - offset] {
            if let Some(pair) = clip(origin, axis, half, half_height) {
                params[count..count + 2].copy_from_slice(&pair);
                count += 2;
            }
        }
    }
    let params = &mut params[..count];
    params.sort_unstable_by(f32::total_cmp);
    let near = 1e-4 * (2. * half_height);
    let mut last = -2. * half_height;
    let mut hits = Vec::new();
    for &t in params.iter() {
        if t - last < near {
            continue;
        }
        last = t;
        let p = center + axis * t;
        let q = V(
            p.0.clamp(-half.0, half.0),
            p.1.clamp(-half.1, half.1),
            p.2.clamp(-half.2, half.2),
        );
        let delta = p - q;
        let d2 = delta.sq();
        // Tangency is excluded, as are interior and near-coincident
        // centers for which snapping cannot determine a reliable normal.
        if d2 >= radius * radius || d2 <= 1e-12 {
            continue;
        }
        let distance = d2.sqrt();
        let separation = distance - radius;
        let local = delta * distance.recip();
        let [u, v, w] = cuboid.rows;
        let normal = V(u.dot(local), v.dot(local), w.dot(local));
        let point = cuboid.apply(q);
        hits.push(ScalarContact {
            point_a: (point + normal * separation).widened(),
            point_b: point.widened(),
            normal_on_b: normal.widened(),
            distance: separation.into(),
        });
    }
    Some(hits)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::{Quat, Vec3};

    fn cube(center: Vec3, half_height: f32) -> Vec<ScalarContact> {
        detect(
            [Frame::new(center, Quat::IDENTITY), Frame::IDENTITY],
            half_height,
            V(1., 1., 1.),
            [0.25, 0.],
        )
        .unwrap()
    }

    #[test]
    fn caps_and_clipped_side_samples_follow_axial_order() {
        let hits = cube(Vec3::X * 1.125, 1.125);
        assert_eq!(hits.len(), 4);
        // Each end and the adjacent clipped sample share a box edge
        // but have distinct normals. Manifold reduction happens later.
        for (hit, (z, nz)) in hits.iter().zip([(-1., -1.), (-1., 0.), (1., 0.), (1., 1.)]) {
            assert_eq!(hit.point_b, Vec3::new(1., 0., z));
            assert!((hit.normal_on_b - Vec3::new(1., 0., nz).normalized()).norm() < 1e-7);
        }
        assert_eq!(hits[1].point_a, Vec3::new(0.875, 0., -1.));
        assert_eq!(hits[2].distance, -0.125);
    }

    #[test]
    fn near_duplicates_keep_first_sorted_parameter() {
        let hits = cube(Vec3::X * 1.125, 1.0001);
        assert_eq!(hits.len(), 2);
        assert!(hits[0].normal_on_b.z < 0.);
        assert_eq!(hits[1].normal_on_b, Vec3::X);
    }

    #[test]
    fn tangency_and_ambiguous_axis_points_are_skipped() {
        for x in [0., 1., 1. + 8. * f64::from(f32::EPSILON), 1.25, 1.5] {
            assert!(cube(Vec3::X * x, 0.25).is_empty());
        }
        assert_eq!(
            cube(Vec3::X * (1. + 9. * f64::from(f32::EPSILON)), 0.25).len(),
            2
        );
    }

    #[test]
    fn rotated_box_uses_outer_extents_and_world_witnesses() {
        let rotation = Quat::new(0.5, 0.5, 0.5, 0.5);
        let cuboid = Frame::new(Vec3::new(2., 3., 4.), rotation);
        let capsule = Frame::new(Vec3::new(2., 4.125, 4.), rotation);
        let hits = detect(
            [capsule, cuboid],
            0.375,
            V(0.9375, 0.9375, 0.9375),
            [0.25, 0.0625],
        )
        .unwrap();
        assert_eq!(hits.len(), 2);
        for (hit, x) in hits.iter().zip([1.625, 2.375]) {
            assert_eq!(hit.normal_on_b, Vec3::Y);
            assert_eq!(hit.distance, -0.125);
            assert_eq!(hit.point_a, Vec3::new(x, 3.875, 4.));
            assert_eq!(hit.point_b, Vec3::new(x, 4., 4.));
        }
    }

    #[test]
    fn tilted_segment_matches_chrono_axis_samples() {
        // Call 15 in mesh-direct-special.csv, zero envelopes. The second
        // sample is the intersection with the unnormalized side segment.
        let capsule = Frame::new(
            Vec3::new(0.37109375, 0.09375, 0.125),
            Quat::from_axis_angle(Vec3::Y, 0.25),
        );
        let hits = detect(
            [capsule, Frame::IDENTITY],
            0.1875,
            V(0.2421875, 0.1796875, 0.2421875),
            [0.125, 0.0078125],
        )
        .unwrap();
        assert_eq!(hits.len(), 2);
        assert_eq!(hits[0].point_b.z, -0.056671082973480225);
        assert_eq!(hits[1].point_b.z, 0.11033401638269424);
    }
}
