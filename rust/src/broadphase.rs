//! Sweep world-space collision bounds on the axis with the widest spread of centers.
//! Rebuild from the validated state each step so edits to radii and poses
//! take effect immediately. The scratch buffers retain their capacity.

use crate::geometry::Aabb;
use crate::math::Vec3;
use crate::physics::Body;

#[derive(Clone, Debug)]
struct Interval {
    id: usize,
    bounds: Aabb,
    min: f64,
    max: f64,
}

#[derive(Clone, Debug, Default)]
pub(crate) struct Sweep {
    intervals: Vec<Interval>,
    pairs: Vec<(usize, usize)>,
}

impl Sweep {
    /// Return (higher ID, lower ID) in the original nested-loop order to
    /// preserve floating-point force accumulation even if the axis changes.
    pub(crate) fn candidates(&mut self, bodies: &[Body]) -> &[(usize, usize)] {
        self.intervals.clear();
        self.pairs.clear();
        let mut bounds = Aabb::default();
        for (id, body) in bodies.iter().enumerate() {
            let aabb = if let Some(shape) = body.cuboid {
                shape.bounds().transform(body.frame())
            } else if let Some(shape) = body.capsule {
                shape.bounds(body.frame())
            } else if body.radius > 0.0 {
                let extent = Vec3::new(body.radius, body.radius, body.radius);
                Aabb {
                    min: body.position - extent,
                    max: body.position + extent,
                }
            } else {
                continue;
            };
            bounds.include(body.position);
            self.intervals.push(Interval {
                id,
                bounds: aabb,
                min: 0.0,
                max: 0.0,
            });
        }
        if self.intervals.len() < 2 {
            return &self.pairs;
        }
        let span = bounds.size();
        let project: fn(Vec3) -> f64 = if span.x >= span.y && span.x >= span.z {
            |p| p.x
        } else if span.y >= span.z {
            |p| p.y
        } else {
            |p| p.z
        };
        for interval in &mut self.intervals {
            interval.min = project(interval.bounds.min);
            interval.max = project(interval.bounds.max);
        }
        self.intervals
            .sort_unstable_by(|a, b| a.min.total_cmp(&b.min));

        for (i, first) in self.intervals.iter().enumerate() {
            let a = &bodies[first.id];
            for second in &self.intervals[i + 1..] {
                if second.min > first.max {
                    break;
                }
                let b = &bodies[second.id];
                if a.fixed && b.fixed {
                    continue;
                }
                if first.bounds.overlaps(second.bounds) {
                    self.pairs
                        .push((first.id.max(second.id), first.id.min(second.id)));
                }
            }
        }
        self.pairs.sort_unstable();
        &self.pairs
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geometry::sphere_sphere;

    fn brute_force(bodies: &[Body]) -> Vec<(usize, usize)> {
        let mut pairs = Vec::new();
        for (i, a) in bodies.iter().enumerate() {
            for (j, b) in bodies[..i].iter().enumerate() {
                if !(a.fixed && b.fixed)
                    && sphere_sphere(a.position, a.radius, b.position, b.radius, 0.0).is_some()
                {
                    pairs.push((i, j));
                }
            }
        }
        pairs
    }

    #[test]
    fn matches_brute_force_across_axes_and_edits() {
        let mut sweep = Sweep::default();
        let mut bodies = Vec::new();
        for i in 0..128 {
            let mut b = Body::new(1.0, Vec3::ZERO).unwrap();
            b.radius = (i % 7) as f64 / 2.0;
            b.fixed = i % 3 == 0;
            bodies.push(b);
        }
        for axis in [Vec3::X, Vec3::Y, Vec3::Z] {
            for (i, body) in bodies.iter_mut().enumerate() {
                body.position = Vec3::new((i % 5) as f64, (i % 7) as f64, (i % 11) as f64)
                    - axis * ((i * 43) % 19) as f64;
                body.fixed = !body.fixed;
            }
            let pairs = sweep.candidates(&bodies);
            let actual: Vec<_> = pairs
                .iter()
                .copied()
                .filter(|&(i, j)| {
                    let (a, b) = (&bodies[i], &bodies[j]);
                    assert!(a.radius > 0.0 && b.radius > 0.0 && !(a.fixed && b.fixed));
                    sphere_sphere(a.position, a.radius, b.position, b.radius, 0.0).is_some()
                })
                .collect();
            let expected = brute_force(&bodies);
            assert!(!expected.is_empty());
            assert_eq!(actual, expected);
        }
        for body in &mut bodies {
            body.radius = 0.0;
        }
        assert!(sweep.candidates(&bodies).is_empty());
    }

    #[test]
    fn sparse_column_with_a_large_fixed_sphere() {
        let mut bodies: Vec<_> = (0..4096)
            .map(|i| {
                let mut b = Body::new(1.0, Vec3::Z * (i as f64 * 3.0)).unwrap();
                b.radius = 1.0;
                b
            })
            .collect();
        let mut sweep = Sweep::default();
        assert!(sweep.candidates(&bodies).is_empty());
        bodies[0].fixed = true;
        bodies[0].radius = 10.0;
        bodies[1].radius = 0.0;
        bodies[2].fixed = true;
        assert_eq!(sweep.candidates(&bodies), &[(3, 0)]);
    }

    #[test]
    fn rebuilds_bounds_after_box_rotation_and_includes_box_pairs() {
        let mut box_body = Body::cuboid(1., Vec3::ZERO, Vec3::new(8., 0.2, 0.2)).unwrap();
        let mut ball = Body::new(1., Vec3::Y * 3.).unwrap();
        ball.radius = 0.5;
        let mut sweep = Sweep::default();
        assert_eq!(
            sweep.candidates(&[box_body.clone(), box_body.clone(), ball.clone()]),
            &[(1, 0)]
        );
        box_body.orientation =
            crate::math::Quat::from_axis_angle(Vec3::Z, std::f64::consts::FRAC_PI_2);
        assert_eq!(
            sweep.candidates(&[box_body.clone(), box_body, ball]),
            &[(1, 0), (2, 0), (2, 1)]
        );
    }
}
