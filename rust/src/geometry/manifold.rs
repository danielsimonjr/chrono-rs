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
//! Altered Rust implementation of the scalar refresh in cbtPersistentManifold.cpp.
//! Single-point refresh for scalar Bullet contact manifolds.
//! Coordinates are in metres. The normal points from B toward A and stays
//! in world axes, even when the local witnesses move with their bodies.
use super::scalar::V;
use crate::math::{Frame, Vec3};

/// A cached pair of witnesses in the respective collision object frames.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ManifoldPoint {
    pub local_a: Vec3,
    pub local_b: Vec3,
    pub normal_on_b: Vec3,
}

/// Reprojected positions and the two independent stages of contact filtering.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RefreshedPoint {
    pub point_a: Vec3,
    pub point_b: Vec3,
    /// Signed normal separation, negative for penetration.
    pub distance: f64,
    /// Squared lateral displacement in square metres.
    pub transverse_squared: f64,
    /// Both separations pass Bullet's inclusive breaking threshold.
    pub retained: bool,
    /// Retained and strictly inside Chrono's combined safe margin.
    pub reported: bool,
}

struct Transform {
    origin: V,
    rows: [V; 3],
}

impl Transform {
    fn new(frame: Frame) -> Option<Self> {
        let q = frame.rotation;
        if !q.is_finite() || (q.norm() - 1.).abs() > 1e-9 {
            return None;
        }
        // ChCollisionModelBullet::SyncPosition casts ChMatrix33 entries
        // individually. Even a tiny difference matters at a zero threshold.
        let (w, x, y, z) = (q.w, q.x, q.y, q.z);
        let rows = [
            Vec3::new(
                2. * (w * w + x * x) - 1.,
                2. * (x * y - w * z),
                2. * (x * z + w * y),
            ),
            Vec3::new(
                2. * (x * y + w * z),
                2. * (w * w + y * y) - 1.,
                2. * (y * z - w * x),
            ),
            Vec3::new(
                2. * (x * z - w * y),
                2. * (y * z + w * x),
                2. * (w * w + z * z) - 1.,
            ),
        ]
        .map(V::narrow);
        Some(Self {
            origin: V::narrow(frame.position),
            rows,
        })
    }

    fn world(&self, local: Vec3) -> V {
        let v = V::narrow(local);
        let [x, y, z] = self.rows;
        V(x.dot(v), y.dot(v), z.dot(v)) + self.origin
    }

    fn local(&self, world: Vec3) -> V {
        let v = V::narrow(world) - self.origin;
        let [x, y, z] = self.rows;
        x * v.0 + y * v.1 + z * v.2
    }
}

impl V {
    fn widened(self) -> Vec3 {
        Vec3::new(self.0.into(), self.1.into(), self.2.into())
    }
}

impl ManifoldPoint {
    /// Cache world witnesses using the collision poses at contact creation.
    /// Preserve the measured unit normal without renormalizing it.
    pub fn from_world(
        a: Frame,
        b: Frame,
        point_a: Vec3,
        point_b: Vec3,
        normal_on_b: Vec3,
    ) -> Option<Self> {
        let point = Self {
            local_a: Transform::new(a)?.local(point_a).widened(),
            local_b: Transform::new(b)?.local(point_b).widened(),
            normal_on_b: V::narrow(normal_on_b).widened(),
        };
        point.valid().then_some(point)
    }

    fn valid(&self) -> bool {
        self.local_a.is_finite()
            && self.local_b.is_finite()
            && (self.normal_on_b.norm() - 1.).abs() <= 1e-4
    }

    /// Recompute contact validity at two current collision poses. Supply the
    /// manifold breaking threshold and sum of both safe margins. The two
    /// tests use scalar Bullet precision and Chrono double precision respectively.
    pub fn refresh(
        self,
        a: Frame,
        b: Frame,
        threshold: f64,
        report_margin: f64,
    ) -> Option<RefreshedPoint> {
        let t = threshold as f32;
        if !self.valid()
            || threshold < 0.
            || !(t * t).is_finite()
            || report_margin < 0.
            || !report_margin.is_finite()
        {
            return None;
        }
        let pa = Transform::new(a)?.world(self.local_a);
        let pb = Transform::new(b)?.world(self.local_b);
        let n = V::narrow(self.normal_on_b);
        let distance = (pa - pb).dot(n);
        // Keep the order of cbtPersistentManifold::refreshContactPoints.
        // Reassociating this subtraction changes which witnesses survive.
        let lateral = (pb - (pa - n * distance)).sq();
        if !distance.is_finite() || !lateral.is_finite() {
            return None;
        }
        let retained = distance <= t && lateral <= t * t;
        Some(RefreshedPoint {
            point_a: pa.widened(),
            point_b: pb.widened(),
            distance: distance.into(),
            transverse_squared: lateral.into(),
            retained,
            reported: retained && f64::from(distance) < report_margin,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::Quat;

    #[test]
    fn inclusive_breaking_threshold_and_strict_reporting_margin() {
        let point = ManifoldPoint {
            local_a: Vec3::ZERO,
            local_b: Vec3::ZERO,
            normal_on_b: Vec3::Z,
        };
        let check = |x, z, margin| {
            let at = Frame::new(Vec3::new(x, 0., z), Quat::IDENTITY);
            point.refresh(at, Frame::IDENTITY, 0.125, margin).unwrap()
        };
        let edge = check(0.125, 0.125, 0.125);
        assert!(edge.retained && !edge.reported);
        assert!(check(0.125, 0.125, 0.125 + f64::EPSILON).reported);
        assert!(!check(0.126, -1., 1.).retained);
        assert!(!check(0., 0.126, 1.).retained);
        assert!(check(0., -1., 0.).reported);
    }

    #[test]
    fn zero_threshold_loses_rounded_box_contact_on_first_refresh() {
        // mesh-box.sh trial 41. The traced scalar normal differs from -Z
        // by one representable step. Normalizing it hides the loss.
        let a = Frame::IDENTITY;
        let b = Frame::new(Vec3::new(0.5, 0.5, 0.1484375), Quat::IDENTITY);
        let pa = Vec3::new(0.5967931747436523, 0.5515828728675842, -2f64.powi(-28));
        let pb = Vec3::new(pa.x, pa.y, -0.03906242549419403);
        let n = -Vec3::Z * (1. - 2f64.powi(-24));
        let point = ManifoldPoint::from_world(a, b, pa, pb, n).unwrap();
        let hit = point.refresh(a, b, 0., 0.01).unwrap();
        assert_eq!(hit.distance, -0.039062418043613434);
        assert_eq!(hit.transverse_squared, 2f64.powi(-54));
        assert!(!hit.retained && !hit.reported);
        assert!(point.refresh(a, b, 2f64.powi(-27), 0.01).unwrap().reported);
    }

    #[test]
    fn witnesses_move_with_each_frame_but_normal_is_world_fixed() {
        let a = Frame::new(Vec3::X, Quat::new(0.5, 0.5, 0.5, 0.5));
        let b = Frame::new(Vec3::Y, a.rotation.conjugate());
        let point =
            ManifoldPoint::from_world(a, b, Vec3::X + Vec3::Y, Vec3::X + Vec3::Y, Vec3::Z).unwrap();
        assert_eq!(point.local_a, Vec3::X);
        assert_eq!(point.local_b, Vec3::Y);
        let hit = point
            .refresh(Frame::IDENTITY, Frame::IDENTITY, 2., 0.)
            .unwrap();
        assert_eq!(hit.point_a, Vec3::X);
        assert_eq!(hit.point_b, Vec3::Y);
        assert_eq!(hit.distance, 0.);
        assert_eq!(hit.transverse_squared, 2.);
    }

    #[test]
    fn invalid_and_overflowing_values_cannot_produce_contacts() {
        let f = Frame::IDENTITY;
        let v = Vec3::ZERO;
        let p = ManifoldPoint::from_world(f, f, v, v, Vec3::X).unwrap();
        for x in [-1., f64::NAN, f64::INFINITY] {
            assert!(p.refresh(f, f, x, 0.).is_none());
            assert!(p.refresh(f, f, 0., x).is_none());
        }
        assert!(ManifoldPoint::from_world(f, f, v, v, v).is_none());
        let large = Frame::new(Vec3::X * f64::MAX, Quat::IDENTITY);
        assert!(p.refresh(large, f, 1., 1.).is_none());
        let bad = Frame {
            position: v,
            rotation: Quat::new(0., 0., 0., 0.),
        };
        assert!(ManifoldPoint::from_world(f, bad, v, v, Vec3::Z).is_none());
    }
}
