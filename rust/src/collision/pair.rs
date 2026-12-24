//! `ChCollisionPair` (src/chrono/collision/ChCollisionPair.h): the record of
//! one collision point between two geometries, with an optional cache of the
//! normal and tangent reactions kept by a persistent contact manifold.
//! Points are in meters in the absolute frame; the normal is stored in single
//! precision, as `ChVector3f`.

use crate::math::Vec3;

/// `ChCollisionPair`. Geometries are referred to by index; the reaction
/// cache is owned by the record instead of pointing into a manifold.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CollisionPair {
    /// `geo1`: the first geometry that generated the pair.
    pub geo1: Option<usize>,
    /// `geo2`: the second geometry.
    pub geo2: Option<usize>,
    /// `p1`: the deepest point on the first geometry, absolute frame.
    pub p1: Vec3,
    /// `p2`: the deepest point on the second geometry, absolute frame.
    pub p2: Vec3,
    /// `normal`: on the surface of the first geometry, single precision.
    pub normal: [f32; 3],
    /// `norm_dist`: the distance along the normal, negative on penetration.
    pub norm_dist: f64,
    /// `just_intersection`: only the intersection is known, not the points.
    pub just_intersection: bool,
    /// `reactions_cache`: the speed reactions N, U, V then the position
    /// reactions N, U, V.
    pub reactions_cache: Option<[f32; 6]>,
}

impl Default for CollisionPair {
    /// `ChCollisionPair()`: no geometries, points at the origin, normal +X.
    fn default() -> Self {
        Self {
            geo1: None,
            geo2: None,
            p1: Vec3::ZERO,
            p2: Vec3::ZERO,
            normal: [1., 0., 0.],
            norm_dist: 0.,
            just_intersection: false,
            reactions_cache: None,
        }
    }
}

impl CollisionPair {
    /// `ChCollisionPair(mgeo1, mgeo2, mp1, mp2, mnormal, mreaction_cache)`.
    /// None for a non-finite point, normal or cached reaction; the distance
    /// can be infinite or NaN, as in [CollisionPair::set].
    pub fn new(
        geo1: Option<usize>,
        geo2: Option<usize>,
        p1: Vec3,
        p2: Vec3,
        normal: [f32; 3],
        reactions_cache: Option<[f32; 6]>,
    ) -> Option<Self> {
        let mut pair = Self::default();
        pair.set(geo1, geo2, p1, p2, normal, reactions_cache)
            .then_some(pair)
    }

    /// `ChCollisionPair(mgeo1, mgeo2)`: a pair that only reports the
    /// intersection. The C++ constructor leaves the reaction cache
    /// uninitialized; here it is absent.
    pub fn intersection(geo1: Option<usize>, geo2: Option<usize>) -> Self {
        Self {
            geo1,
            geo2,
            just_intersection: true,
            ..Self::default()
        }
    }

    /// `Set`: store all data at once. The distance is `Vdot(normal, p2 - p1)`,
    /// which C++ sums in double precision and returns as a float, so finite
    /// points far apart give an infinite or NaN distance. Rejects a non-finite
    /// point, normal or cached reaction and keeps the record.
    pub fn set(
        &mut self,
        geo1: Option<usize>,
        geo2: Option<usize>,
        p1: Vec3,
        p2: Vec3,
        normal: [f32; 3],
        reactions_cache: Option<[f32; 6]>,
    ) -> bool {
        let finite = p1.is_finite()
            && p2.is_finite()
            && normal.iter().all(|v| v.is_finite())
            && reactions_cache.is_none_or(|c| c.iter().all(|v| v.is_finite()));
        // The difference of finite points can overflow: C++ keeps the
        // infinite or, from 0 * inf or inf - inf, NaN distance.
        let d = p2 - p1;
        let dist =
            (f64::from(normal[0]) * d.x + f64::from(normal[1]) * d.y) + f64::from(normal[2]) * d.z;
        // Vdot returns the type of its first argument, float.
        let dist = dist as f32;
        if !finite {
            return false;
        }
        *self = Self {
            geo1,
            geo2,
            p1,
            p2,
            normal,
            norm_dist: f64::from(dist),
            just_intersection: false,
            reactions_cache,
        };
        true
    }

    /// `SwapGeometries`: exchange the geometries and the points and reverse
    /// the normal. The distance keeps its value.
    pub fn swap_geometries(&mut self) {
        std::mem::swap(&mut self.geo1, &mut self.geo2);
        std::mem::swap(&mut self.p1, &mut self.p2);
        self.normal = self.normal.map(|v| -v);
    }

    /// `CacheFetchSpeedSolutionFromManifold`: the cached N, U, V speed
    /// reactions. None without a cache, where C++ leaves its outputs as given.
    pub fn cache_fetch_speed(&self) -> Option<[f32; 3]> {
        self.reactions_cache.map(|c| [c[0], c[1], c[2]])
    }

    /// `CacheFetchPositionSolutionFromManifold`: the cached position
    /// reactions, None without a cache.
    pub fn cache_fetch_position(&self) -> Option<[f32; 3]> {
        self.reactions_cache.map(|c| [c[3], c[4], c[5]])
    }

    /// `CacheStoreSpeedSolutionIntoManifold`. False, with nothing stored,
    /// without a cache or for a non-finite reaction.
    pub fn cache_store_speed(&mut self, reactions: [f32; 3]) -> bool {
        self.store(0, reactions)
    }

    /// `CacheStorePositionSolutionIntoManifold`. False, with nothing stored,
    /// without a cache or for a non-finite reaction.
    pub fn cache_store_position(&mut self, reactions: [f32; 3]) -> bool {
        self.store(3, reactions)
    }

    fn store(&mut self, offset: usize, reactions: [f32; 3]) -> bool {
        match &mut self.reactions_cache {
            Some(cache) if reactions.iter().all(|v| v.is_finite()) => {
                cache[offset..offset + 3].copy_from_slice(&reactions);
                true
            }
            _ => false,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn distance_is_a_float_and_swap_reverses_the_normal() {
        let p1 = Vec3::new(0.1, 0.2, 0.3);
        let p2 = Vec3::new(0.1, 0.2, 0.3 + 1. / 3.);
        let mut pair = CollisionPair::new(Some(4), None, p1, p2, [0., 0., 1.], None).unwrap();
        assert_eq!(pair.norm_dist, f64::from((1. / 3.) as f32));
        assert_ne!(pair.norm_dist, p2.z - p1.z);
        pair.swap_geometries();
        assert_eq!((pair.geo1, pair.geo2), (None, Some(4)));
        assert_eq!((pair.p1, pair.p2), (p2, p1));
        assert_eq!(pair.normal, [-0., -0., -1.]);
        assert!(pair.cache_fetch_speed().is_none());
        assert!(!pair.cache_store_speed([1., 2., 3.]));
        let saved = pair;
        assert!(!pair.set(None, None, Vec3::ZERO, Vec3::X, [f32::NAN, 0., 0.], None));
        assert_eq!(pair, saved);
    }
}
