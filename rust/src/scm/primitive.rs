//! Lowest rigid surface at each covered SCM grid node.
use super::Grid;
use crate::{
    lidar::line_entry,
    math::{Frame, Vec3},
    physics::Body,
};

/// Cast upward from below the body without clipping at the soil level.
/// Tangent rays may be omitted, as in the sensor intersection routines.
pub(super) fn rasterize(
    body: &Body,
    grid: &Grid,
    remaining: &mut usize,
    mut emit: impl FnMut(usize, f64),
) -> Option<()> {
    body.validate().ok()?;
    if body.orientation.norm() < f64::MIN_POSITIVE {
        return None;
    }
    let (shape, pose) = body.primitive()?;
    let pose = grid.local_pose(pose);
    // Bound squared chord calculations independently of world translation.
    let bounds = shape.bounds(Frame {
        position: Vec3::ZERO,
        ..pose
    });
    let min = pose.position + bounds.min;
    let max = pose.position + bounds.max;
    if !min.is_finite() || !max.is_finite() || !bounds.max.norm_squared().is_finite() {
        return None;
    }
    let [xs, ys] = grid.range(min, max)?;
    if xs.is_empty() || ys.is_empty() {
        return Some(());
    }
    // Charge the projected box before any ray tests, including misses.
    *remaining = remaining.checked_sub(xs.len().checked_mul(ys.len())?)?;
    let inverse = pose.rotation.conjugate();
    let up = inverse.rotate(Vec3::Z).normalized();
    for row in ys {
        let start = row.checked_mul(grid.columns)?;
        for column in xs.clone() {
            let index = start.checked_add(column)?;
            let p = grid.point(index);
            // The reference point shares the body's Z coordinate. This keeps
            // the local ray short even far from the grid's reference plane.
            let origin =
                inverse.rotate(Vec3::new(p.x - pose.position.x, p.y - pose.position.y, 0.));
            if !origin.is_finite() {
                return None;
            }
            if let Some(t) = line_entry(shape, origin, up) {
                let z = pose.position.z + t;
                if !z.is_finite() {
                    return None;
                }
                emit(index, z);
            }
        }
    }
    Some(())
}

#[cfg(test)]
mod tests {
    use super::super::MAX_TESTS;
    use super::*;
    use crate::{math::Quat, soil::Soil};
    use std::f64::consts::{FRAC_PI_2, FRAC_PI_4, SQRT_2};

    fn grid() -> Grid {
        Grid::new(Vec3::new(-2., -1., 50.), 9, 5, 0.5, Soil::default()).unwrap()
    }

    fn sample(body: &Body) -> [Option<f64>; 45] {
        let mut result = [None; 45];
        let mut remaining = MAX_TESTS;
        rasterize(body, &grid(), &mut remaining, |i, z| {
            assert!(z.is_finite() && result[i].replace(z).is_none());
        })
        .unwrap();
        result
    }

    fn check(actual: Option<f64>, expected: f64) {
        assert!(
            (actual.unwrap() - expected).abs() < 1e-12,
            "{actual:?} vs {expected}"
        );
    }

    #[test]
    fn sphere_clips_only_to_the_xy_grid_and_matches_a_zero_length_capsule() {
        let mut ball = Body::new(1., Vec3::new(-2., -1., -5.)).unwrap();
        ball.radius = 0.8;
        let heights = sample(&ball);
        assert_eq!(heights.iter().flatten().count(), 4);
        check(heights[0], -5.8);
        check(heights[1], -5. - 0.39_f64.sqrt());
        check(heights[9], -5. - 0.39_f64.sqrt());
        check(heights[10], -5. - 0.14_f64.sqrt());
        let mut capsule = Body::capsule(1., ball.position, ball.radius, 0.).unwrap();
        capsule.orientation = Quat::from_axis_angle(Vec3::X, FRAC_PI_4);
        for (a, b) in sample(&capsule).into_iter().zip(heights) {
            if let Some(z) = b {
                check(a, z);
            } else {
                assert!(a.is_none());
            }
        }
        ball.position.x = 4.;
        assert_eq!(sample(&ball), [None; 45]);
    }

    #[test]
    fn tilted_box_has_entries_on_both_sides_of_center_height() {
        let mut body = Body::cuboid(1., 60. * Vec3::Z, Vec3::new(2.1, 1.2, 0.5)).unwrap();
        body.orientation = Quat::from_axis_angle(Vec3::Y, FRAC_PI_4);
        let heights = sample(&body);
        for (i, x) in [(21, -0.5), (22, 0.), (23, 0.5)] {
            check(heights[i], 60. - 0.25 * SQRT_2 - x);
        }
        assert_eq!(heights[4], None);
    }

    #[test]
    fn flat_caps_and_rounded_ends_have_distinct_footprints() {
        let mut cylinder = Body::cylinder(1., Vec3::Z, 0.625, 1.5).unwrap();
        let mut capsule = Body::capsule(1., Vec3::Z, 0.625, 1.5).unwrap();
        check(sample(&cylinder)[22], 0.25);
        check(sample(&capsule)[22], -0.375);
        cylinder.orientation = Quat::from_axis_angle(Vec3::Y, FRAC_PI_2);
        capsule.orientation = cylinder.orientation;
        let flat = sample(&cylinder);
        let round = sample(&capsule);
        for table in [flat, round] {
            check(table[22], 0.375);
            check(table[32], 0.625);
        }
        assert_eq!(flat[24], None);
        check(
            round[24],
            1. - (0.625_f64.powi(2) - 0.25_f64.powi(2)).sqrt(),
        );
        let mut tilted = Body::cylinder(1., Vec3::ZERO, 0.8, 0.5).unwrap();
        tilted.orientation = Quat::from_axis_angle(Vec3::Y, FRAC_PI_4);
        let heights = sample(&tilted);
        check(heights[22], -0.25 * SQRT_2);
        check(heights[23], 0.5 - 0.8 * SQRT_2);
    }

    #[test]
    fn malformed_or_unrepresentable_shapes_emit_nothing() {
        let invalid = |b: &Body| {
            let mut remaining = MAX_TESTS;
            assert!(rasterize(b, &grid(), &mut remaining, |_, _| panic!()).is_none());
            assert_eq!(remaining, MAX_TESTS);
        };
        let mut body = Body::new(1., Vec3::ZERO).unwrap();
        invalid(&body);
        body.radius = f64::MAX;
        invalid(&body);
        body.radius = 1.;
        body.orientation = Quat::new(0., 0., 0., 0.);
        invalid(&body);
        body.orientation = Quat::IDENTITY;
        body.cuboid = crate::geometry::Cuboid::new(Vec3::new(1., 1., 1.));
        invalid(&body);
    }
}
