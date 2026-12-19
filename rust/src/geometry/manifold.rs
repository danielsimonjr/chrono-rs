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
use super::scalar::{Transform, V};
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

/// A geometric contact and the signed distance from its last detection or
/// refresh. Bullet uses this stored distance before projecting the next frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CachedContact {
    pub point: ManifoldPoint,
    pub distance: f64,
}

impl CachedContact {
    fn scalar(self) -> Option<Self> {
        let distance = self.distance as f32;
        let point = ManifoldPoint {
            local_a: V::narrow(self.point.local_a).widened(),
            local_b: V::narrow(self.point.local_b).widened(),
            normal_on_b: V::narrow(self.point.normal_on_b).widened(),
        };
        (point.valid() && distance.is_finite()).then_some(Self {
            point,
            distance: distance.into(),
        })
    }
}

/// The geometric portion of a persistent Bullet manifold, in slot order.
/// Keep one per ordered collider pair. Chrono clears triangle-versus-convex
/// manifolds on each pass, so those pairs do not use persistent history.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ContactManifold {
    points: Vec<CachedContact>,
}

impl ContactManifold {
    /// Change which collider owns each local frame without refreshing the
    /// stored separations or disturbing the order of the contact points.
    pub(super) fn reverse_pair(&mut self) {
        for contact in &mut self.points {
            let point = &mut contact.point;
            std::mem::swap(&mut point.local_a, &mut point.local_b);
            point.normal_on_b = -point.normal_on_b;
        }
    }

    /// Restore up to four contacts, rounding each component to scalar precision.
    pub fn from_points(points: &[CachedContact]) -> Option<Self> {
        if points.len() > 4 {
            return None;
        }
        Some(Self {
            points: points
                .iter()
                .copied()
                .map(CachedContact::scalar)
                .collect::<Option<_>>()?,
        })
    }

    pub fn points(&self) -> &[CachedContact] {
        &self.points
    }

    /// Insert or replace one candidate, then refresh all retained points.
    /// Pass None to refresh without insertion. Invalid input leaves the
    /// manifold unchanged. The breaking threshold is in metres.
    pub fn update(
        &mut self,
        a: Frame,
        b: Frame,
        candidate: Option<CachedContact>,
        threshold: f64,
    ) -> Option<()> {
        let t = threshold as f32;
        if threshold < 0. || !(t * t).is_finite() {
            return None;
        }
        for pose in [a, b] {
            if !Transform::new(pose)?.origin.widened().is_finite() {
                return None;
            }
        }
        let mut next = self.clone();
        if let Some(candidate) = candidate {
            let candidate = candidate.scalar()?;
            if candidate.distance <= f64::from(t) {
                next.insert(candidate, t * t)?;
            }
        }
        next.refresh_slots(a, b, threshold, 0.)?;
        *self = next;
        Some(())
    }

    // Reverse traversal makes swap_remove safe. Keep the corresponding
    // refreshed witnesses in the same slot order for immediate reporting.
    fn refresh_slots(
        &mut self,
        a: Frame,
        b: Frame,
        threshold: f64,
        margin: f64,
    ) -> Option<[Option<RefreshedPoint>; 4]> {
        let mut slots = [None; 4];
        for i in (0..self.points.len()).rev() {
            let hit = self.points[i].point.refresh(a, b, threshold, margin)?;
            if hit.retained {
                self.points[i].distance = hit.distance;
                slots[i] = Some(hit);
            } else {
                self.points.swap_remove(i);
                slots.swap(i, self.points.len());
            }
        }
        Some(slots)
    }

    pub(super) fn clear(&mut self) {
        self.points.clear();
    }

    // Retain refreshed slots even when the reporting margin excludes them.
    pub(super) fn report_pair(
        &mut self,
        a: Frame,
        b: Frame,
        threshold: f64,
        margin: f64,
    ) -> Option<impl Iterator<Item = (Vec3, RefreshedPoint)> + '_> {
        let slots = self.refresh_slots(a, b, threshold, margin)?;
        Some(
            self.points
                .iter()
                .zip(slots.into_iter().flatten())
                .filter(|(_, hit)| hit.reported)
                .map(|(entry, hit)| (entry.point.normal_on_b, hit)),
        )
    }

    pub(super) fn insert(&mut self, candidate: CachedContact, mut shortest: f32) -> Option<()> {
        let anchor = |p: CachedContact| V::narrow(p.point.local_a);
        let p = anchor(candidate);
        let mut nearest = None;
        for (i, &old) in self.points.iter().enumerate() {
            let d = (anchor(old) - p).sq();
            if d < shortest {
                shortest = d;
                nearest = Some(i);
            }
        }
        if let Some(i) = nearest {
            self.points[i] = candidate;
        } else if self.points.len() < 4 {
            self.points.push(candidate);
        } else {
            // cbtPersistentManifold::sortCachedPoints with the default
            // three-point area approximation. Tied scores favor slot zero
            // even when all four scores vanish on a collinear patch.
            let mut deepest = candidate.distance;
            let mut protected = None;
            for (i, old) in self.points.iter().enumerate() {
                if old.distance < deepest {
                    deepest = old.distance;
                    protected = Some(i);
                }
            }
            let mut best = 0.;
            let mut slot = 0;
            for (i, [j, k, l]) in [[1, 2, 3], [0, 2, 3], [0, 1, 3], [0, 1, 2]]
                .into_iter()
                .enumerate()
            {
                if protected == Some(i) {
                    continue;
                }
                let area = (p - anchor(self.points[j]))
                    .cross(anchor(self.points[l]) - anchor(self.points[k]))
                    .sq();
                if !area.is_finite() {
                    return None;
                }
                if area > best {
                    best = area;
                    slot = i;
                }
            }
            self.points[slot] = candidate;
        }
        Some(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::Quat;

    fn entry(p: Vec3, distance: f64) -> CachedContact {
        CachedContact {
            point: ManifoldPoint {
                local_a: p,
                local_b: p,
                normal_on_b: Vec3::Z,
            },
            distance,
        }
    }

    #[test]
    fn reporting_a_triangle_pair_preserves_swapped_slots_and_filters_margin() {
        let mut points = [entry(Vec3::ZERO, 0.); 4];
        for (i, p) in points.iter_mut().enumerate() {
            p.point.local_a = Vec3::X * i as f64;
            p.point.local_b = p.point.local_a;
        }
        // Remove slot 0 for transverse slip. Slot 3 moves to the front.
        // Slot 2 survives the cache threshold but fails the strict margin.
        points[0].point.local_a += Vec3::Y;
        points[2].point.local_a += Vec3::Z * 0.125;
        points[3].point.normal_on_b = Vec3::Y;
        let mut m = ContactManifold::from_points(&points).unwrap();
        let hits: Vec<_> = m
            .report_pair(Frame::IDENTITY, Frame::IDENTITY, 0.25, 0.125)
            .unwrap()
            .map(|(n, p)| (n, p.point_a))
            .collect();
        assert_eq!(hits, [(Vec3::Y, 3. * Vec3::X), (Vec3::Z, Vec3::X)]);
        assert_eq!(m.points().len(), 3);
        m.clear();
        assert!(m.points().is_empty());
    }

    #[test]
    fn cache_uses_strict_nearest_and_inclusive_depth_limits() {
        let f = Frame::IDENTITY;
        let mut m = ContactManifold::default();
        for x in [0., 0.25, 0.125] {
            m.update(f, f, Some(entry(x * Vec3::X, 0.25)), 0.25)
                .unwrap();
        }
        // The second point is exactly one threshold away. The third
        // replaces the first of its two equidistant neighbors.
        assert_eq!(
            m.points(),
            &[entry(0.125 * Vec3::X, 0.), entry(0.25 * Vec3::X, 0.)]
        );
        let before = m.clone();
        m.update(f, f, Some(entry(Vec3::Y, 0.5)), 0.25).unwrap();
        assert_eq!(m, before);
        assert!(m
            .update(f, f, Some(entry(Vec3::Y, f64::NAN)), 0.25)
            .is_none());
        assert_eq!(m, before);
        assert!(ContactManifold::from_points(&[entry(Vec3::X, 0.); 5]).is_none());
    }

    #[test]
    fn cache_protects_previous_depth_before_refreshing() {
        let f = Frame::IDENTITY;
        let square = [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::X + Vec3::Y];
        let mut points = square.map(|p| entry(p, 0.));
        points[3].distance = -1.;
        let mut m = ContactManifold::from_points(&points).unwrap();
        m.update(f, f, Some(entry(-Vec3::X - Vec3::Y, -0.5)), 0.)
            .unwrap();
        // Slot three would produce the highest area. Protect it and
        // choose the first of the remaining three equal scores.
        assert_eq!(m.points()[3], entry(Vec3::X + Vec3::Y, 0.));
        assert_eq!(m.points()[0], entry(-Vec3::X - Vec3::Y, 0.));
        let moved = Frame::new(Vec3::X, crate::math::Quat::IDENTITY);
        m.update(moved, f, None, 0.).unwrap();
        assert!(m.points().is_empty());
    }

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
