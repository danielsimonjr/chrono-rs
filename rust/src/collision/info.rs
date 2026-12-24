//! `ChCollisionInfo` (src/chrono/collision/ChCollisionInfo.h): the geometric
//! record of one collision pair that a collision system reports, and the
//! default effective radius of curvature of SMC contacts. Points are in
//! meters in the absolute frame.

use crate::math::Vec3;
use std::cell::Cell;

/// The default effective radius of curvature in C++, in meters.
pub const DEFAULT_EFFECTIVE_CURVATURE_RADIUS: f64 = 0.1;

thread_local! {
    // C++ keeps one value per process; a Wasm instance runs on one thread,
    // and native threads (parallel tests) each start from the C++ default.
    static DEFAULT_RADIUS: Cell<f64> = const { Cell::new(DEFAULT_EFFECTIVE_CURVATURE_RADIUS) };
}

/// `ChCollisionInfo`. Models and shapes are referred to by index: the model
/// (body) index and the shape index within its model.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CollisionInfo {
    /// `modelA`.
    pub model_a: Option<usize>,
    /// `modelB`.
    pub model_b: Option<usize>,
    /// `shapeA`: the collision shape in model A.
    pub shape_a: Option<usize>,
    /// `shapeB`: the collision shape in model B.
    pub shape_b: Option<usize>,
    /// `vpA`: the collision point on A.
    pub vp_a: Vec3,
    /// `vpB`: the collision point on B.
    pub vp_b: Vec3,
    /// `vN`: the collision normal with respect to A.
    pub vn: Vec3,
    /// `distance`: negative on penetration.
    pub distance: f64,
    /// `eff_radius`: the effective radius of curvature (SMC only).
    pub eff_radius: f64,
    /// `reaction_cache`: the persistent reaction cache, owned here: the
    /// normal and two tangential impulses, then the three rolling and
    /// spinning impulses that ChContactNSCrolling reads.
    pub reaction_cache: Option<[f32; 6]>,
}

impl Default for CollisionInfo {
    /// `ChCollisionInfo()`: no models or shapes, normal +X and the current
    /// default effective radius.
    fn default() -> Self {
        Self {
            model_a: None,
            model_b: None,
            shape_a: None,
            shape_b: None,
            vp_a: Vec3::ZERO,
            vp_b: Vec3::ZERO,
            vn: Vec3::X,
            distance: 0.,
            eff_radius: Self::default_effective_curvature_radius(),
            reaction_cache: None,
        }
    }
}

impl CollisionInfo {
    /// `ChCollisionInfo(other, swap)`: a copy, with the models swapped when
    /// `swap` is true.
    #[must_use]
    pub fn copied(&self, swap: bool) -> Self {
        let mut copy = *self;
        if swap {
            copy.swap_models();
        }
        copy
    }

    /// `SwapModels`: exchange the models, shapes and points and reverse the
    /// normal. Distance, radius and cache keep their values.
    pub fn swap_models(&mut self) {
        std::mem::swap(&mut self.model_a, &mut self.model_b);
        std::mem::swap(&mut self.shape_a, &mut self.shape_b);
        std::mem::swap(&mut self.vp_a, &mut self.vp_b);
        self.vn = -self.vn;
    }

    /// True when every point, the normal, the distance and the cache are
    /// finite and the effective radius is finite and not negative. C++ checks
    /// nothing; callers of the port reject a record that fails.
    pub fn is_valid(&self) -> bool {
        self.vp_a.is_finite()
            && self.vp_b.is_finite()
            && self.vn.is_finite()
            && self.distance.is_finite()
            && self.eff_radius.is_finite()
            && self.eff_radius >= 0.
            && self
                .reaction_cache
                .is_none_or(|c| c.iter().all(|x| x.is_finite()))
    }

    /// `SetDefaultEffectiveCurvatureRadius`, in meters. Records created after
    /// the call, and the Bullet contacts of the port, use it. C++ accepts any
    /// value; a radius that is not positive and finite is rejected here with
    /// the default kept.
    pub fn set_default_effective_curvature_radius(radius: f64) -> bool {
        if !(radius > 0. && radius.is_finite()) {
            return false;
        }
        DEFAULT_RADIUS.set(radius);
        true
    }

    /// `GetDefaultEffectiveCurvatureRadius`, in meters.
    pub fn default_effective_curvature_radius() -> f64 {
        DEFAULT_RADIUS.get()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn swap_and_default_radius() {
        let mut info = CollisionInfo {
            model_a: Some(1),
            shape_b: Some(4),
            vp_a: Vec3::X,
            vn: Vec3::new(0., -0., 1.),
            ..CollisionInfo::default()
        };
        assert_eq!(info.eff_radius, 0.1);
        let swapped = info.copied(true);
        info.swap_models();
        assert_eq!(swapped, info);
        assert_eq!(
            (info.model_b, info.shape_a, info.vp_b),
            (Some(1), Some(4), Vec3::X)
        );
        assert_eq!(info.vn.z, -1.);
        assert!(!CollisionInfo::set_default_effective_curvature_radius(-1.));
        assert!(CollisionInfo::set_default_effective_curvature_radius(0.25));
        assert_eq!(CollisionInfo::default().eff_radius, 0.25);
        assert!(CollisionInfo::set_default_effective_curvature_radius(0.1));
    }
}
