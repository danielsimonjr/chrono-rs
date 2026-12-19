/*
Bullet Continuous Collision Detection and Physics Library
Copyright (c) 2003-2006 Erwin Coumans  http://continuousphysics.com/Bullet/

This software is provided 'as-is', without any express or implied warranty.
In no event will the authors be held liable for any damages arising from the use of this software.
Permission is granted to anyone to use this software for any purpose,
including commercial applications, and to alter it and redistribute it freely,
subject to the following restrictions:

1. The origin of this software must not be misrepresented; you must not claim that you wrote the original software. If you use this software in a product, an acknowledgment in the product documentation would be appreciated but is not required.
2. Altered source versions must be plainly marked as such, and must not be misrepresented as being the original software.
3. This notice may not be removed or altered from any source distribution.
*/
//! Altered Rust implementation of cbtGjkPairDetector's scalar distance path.
//! This stage handles separated cores, including overlapping margin layers.
use super::{
    scalar::{Core, Transform, V},
    simplex::Simplex,
};
use crate::math::{Frame, Vec3};

/// A triangle and a box or Z cylinder in scalar Bullet collision coordinates.
/// Half dimensions describe the bare core. Margins include collision envelopes.
#[derive(Clone, Copy, Debug)]
pub struct TrianglePair {
    pub triangle: [Vec3; 3],
    pub mesh_frame: Frame,
    pub primitive_frame: Frame,
    /// Cylinders use (radius, radius, half height).
    pub half: Vec3,
    pub cylinder: bool,
    /// True when the mesh is manifold body A.
    pub mesh_first: bool,
    pub mesh_margin: f64,
    pub primitive_margin: f64,
}

/// World-space witnesses at creation, before manifold refresh.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ScalarContact {
    pub point_a: Vec3,
    pub point_b: Vec3,
    pub normal_on_b: Vec3,
    pub distance: f64,
}

impl TrianglePair {
    pub(crate) fn valid(&self, threshold: f64) -> bool {
        let [a, b, c] = self.triangle.map(V::narrow);
        let area = (b - a).cross(c - a).sq();
        let half = self.half;
        let limit = self.mesh_margin as f32 + self.primitive_margin as f32 + threshold as f32;
        (limit * limit).is_finite()
            && area.is_finite()
            && area > 0.
            && [half.x, half.y, half.z]
                .into_iter()
                .all(|v| v > 0. && (v as f32).is_normal())
            && (!self.cylinder || half.x == half.y)
            && [self.mesh_margin, self.primitive_margin, threshold]
                .into_iter()
                .all(|v| v >= 0. && (v as f32).is_finite())
            && [self.mesh_frame, self.primitive_frame].iter().all(|f| {
                V::narrow(f.position).widened().is_finite()
                    && (f.rotation.norm() - 1.).abs() <= 1e-9
            })
    }

    /// Generate a single scalar GJK witness pair. None means outside the
    /// detection range, invalid input, or a case requiring a penetration
    /// query. No broad-phase bounds or manifold refresh are applied.
    pub fn separated_contact(&self, threshold: f64) -> Option<ScalarContact> {
        if !self.valid(threshold) {
            return None;
        }
        let mut mesh = Transform::new(self.mesh_frame)?;
        let mut shape = Transform::new(self.primitive_frame)?;
        let offset = (mesh.origin + shape.origin) * 0.5;
        mesh.origin = mesh.origin - offset;
        shape.origin = shape.origin - offset;
        let tri = self.triangle.map(V::narrow);
        let h = V::narrow(self.half);
        let core = if self.cylinder {
            Core::Cylinder {
                radius: h.0,
                half_height: h.2,
            }
        } else {
            Core::Box(h)
        };
        let support = |axis: V| {
            let d = if self.mesh_first { axis } else { -axis };
            let local = mesh.inverse_rotate(-d);
            let mut p = tri[0];
            for other in &tri[1..] {
                if other.dot(local) >= p.dot(local) {
                    p = *other;
                }
            }
            let p = mesh.apply(p);
            let q = shape.apply(core.support(shape.inverse_rotate(d)));
            if self.mesh_first {
                (p, q)
            } else {
                (q, p)
            }
        };
        let margin = self.mesh_margin as f32 + self.primitive_margin as f32;
        let margin_b = if self.mesh_first {
            self.primitive_margin
        } else {
            self.mesh_margin
        } as f32;
        let limit = margin + threshold as f32;
        let max_sq = limit * limit;

        let mut axis = V(0., 1., 0.);
        let mut squared = 1e18f32;
        let mut simplex = Simplex::default();
        for _ in 0..1002 {
            let (a, b) = support(axis);
            let w = a - b;
            if !w.sq().is_finite() {
                return None;
            }
            let delta = axis.dot(w);
            if delta > 0. && delta * delta > squared * max_sq {
                break;
            }
            if simplex.contains(w) || squared - delta <= squared * 1e-6 {
                break;
            }
            // A coplanar fourth support can make the volume test
            // degenerate. Bullet still evaluates the last valid simplex.
            let Some(next) = simplex.push(a, b) else {
                break;
            };
            let previous = squared;
            squared = next.sq();
            if !squared.is_finite() || squared < 1e-6 {
                return None;
            }
            // Bullet keeps the old axis but the newly computed simplex
            // witnesses and squared distance when progress stalls.
            if previous - squared <= f32::EPSILON * previous {
                break;
            }
            axis = next;
        }
        let (_, b) = simplex.witnesses()?;
        let inverse = axis.len().recip();
        let normal = axis * inverse;
        let distance = inverse.recip() - margin;
        if distance > threshold as f32 || (distance >= 0. && distance * distance >= max_sq) {
            return None;
        }
        let (p, q) = support(axis);
        if axis.dot(p - q) <= 0. {
            return None;
        }
        let point_b = (b + axis * (margin_b / squared.sqrt())) + offset;
        let point_a = point_b + normal * distance;
        let hit = ScalarContact {
            point_a: point_a.widened(),
            point_b: point_b.widened(),
            normal_on_b: normal.widened(),
            distance: distance.into(),
        };
        (hit.point_a.is_finite() && hit.point_b.is_finite() && hit.distance.is_finite())
            .then_some(hit)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{geometry::ManifoldPoint, math::Quat};

    fn pair() -> TrianglePair {
        TrianglePair {
            triangle: [Vec3::ZERO, 2. * Vec3::X, 2. * Vec3::Y],
            mesh_frame: Frame::IDENTITY,
            primitive_frame: Frame::new(Vec3::new(0.5, 0.5, 0.203125), Quat::IDENTITY),
            half: Vec3::new(0.25, 0.125, 0.1875),
            cylinder: false,
            mesh_first: true,
            mesh_margin: 0.03125,
            primitive_margin: 0.,
        }
    }

    #[test]
    fn flat_box_dispatch_order_changes_rounding() {
        let mut p = pair();
        let forward = p.separated_contact(0.).unwrap();
        assert_eq!(forward.distance, -0.015625);
        let eps = 2f64.powi(-19);
        assert_eq!(forward.normal_on_b, Vec3::new(eps, -eps, -1.));
        p.mesh_first = false;
        let reverse = p.separated_contact(0.).unwrap();
        assert_eq!(reverse.distance, forward.distance);
        assert_eq!(reverse.normal_on_b, Vec3::new(2. * eps, -2. * eps, 1.));
        assert_ne!(reverse.point_b, forward.point_a);
    }

    #[test]
    fn coplanar_fourth_support_preserves_the_previous_pair() {
        // C++ mesh-box trial 334, a contact on the back of the sheet.
        let mut p = pair();
        p.mesh_margin = 0.015625;
        p.primitive_frame.position.z = -0.1953125;
        let hit = p.separated_contact(0.).unwrap();
        assert_eq!(hit.distance, -0.0078125);
        let point = ManifoldPoint::from_world(
            p.mesh_frame,
            p.primitive_frame,
            hit.point_a,
            hit.point_b,
            hit.normal_on_b,
        )
        .unwrap();
        let result = point
            .refresh(p.mesh_frame, p.primitive_frame, 0., 0.)
            .unwrap();
        assert_eq!(result.distance, hit.distance);
        assert!(result.reported);
    }

    #[test]
    fn distances_follow_the_transformed_triangle_and_cylinder() {
        let mut p = pair();
        p.half = Vec3::new(0.1875, 0.1875, 0.25);
        p.cylinder = true;
        let frame = Frame::new(Vec3::new(1., 2., 3.), Quat::new(0.5, 0.5, 0.5, 0.5));
        p.mesh_frame = frame;
        p.primitive_frame = frame * Frame::new(Vec3::new(0.5, 0.5, 0.265625), Quat::IDENTITY);
        let c = p.separated_contact(0.).unwrap();
        assert!((c.distance + 0.015625).abs() < 1e-6);
        assert!((c.normal_on_b + Vec3::X).norm() < 1e-4);
        p.primitive_frame.position.x += 1.;
        assert!(p.separated_contact(0.).is_none());
    }

    #[test]
    fn invalid_geometry_and_intersecting_cores_produce_no_distance_witness() {
        let mut p = pair();
        p.primitive_frame.position.z = 0.15;
        assert!(p.separated_contact(0.).is_none());
        assert!(!p.valid(f64::NAN));
        assert!(!p.valid(1e30));
        p.triangle[1] = p.triangle[0];
        assert!(!p.valid(0.));
    }
}
