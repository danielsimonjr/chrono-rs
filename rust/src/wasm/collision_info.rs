//! `ChCollisionInfo`: one record kept between calls, and the default
//! effective radius of curvature. Model and shape indices are given as
//! numbers, -1 for none. `collision_info_state` writes 16 values: modelA,
//! modelB, shapeA, shapeB, vpA, vpB, vN, distance, eff_radius, has cache,
//! then the six cached reactions, if any.
use super::geometry::DATA;
use crate::collision::CollisionInfo;
use crate::math::Vec3;
use std::cell::RefCell;

thread_local! {
    static INFO: RefCell<CollisionInfo> = RefCell::new(CollisionInfo::default());
}

fn index(x: f64) -> Option<Option<usize>> {
    if x == -1. {
        Some(None)
    } else if x.fract() == 0. && (0. ..=f64::from(u32::MAX)).contains(&x) {
        Some(Some(x as usize))
    } else {
        None
    }
}

fn number(g: Option<usize>) -> f64 {
    g.map_or(-1., |g| g as f64)
}

/// `ChCollisionInfo()`, with the current default effective radius.
#[no_mangle]
pub extern "C" fn collision_info_reset() {
    INFO.set(CollisionInfo::default());
}

/// Fill every field: vpA, vpB, vN, distance and eff_radius follow in DATA
/// (11 values), then the six cached reactions when `cached` is true. False,
/// with the record kept, for an invalid index or value.
#[no_mangle]
pub extern "C" fn collision_info_set(
    model_a: f64,
    model_b: f64,
    shape_a: f64,
    shape_b: f64,
    cached: bool,
) -> bool {
    let (Some(model_a), Some(model_b), Some(shape_a), Some(shape_b)) = (
        index(model_a),
        index(model_b),
        index(shape_a),
        index(shape_b),
    ) else {
        return false;
    };
    let info = DATA.with_borrow(|d| {
        if d.len() != if cached { 17 } else { 11 } {
            return None;
        }
        // float array: reject values a float cannot hold.
        let float = |x: f64| (x as f32).is_finite().then_some(x as f32);
        let reaction_cache = if cached {
            let c = d[11..17]
                .iter()
                .map(|&x| float(x))
                .collect::<Option<Vec<_>>>()?;
            Some([c[0], c[1], c[2], c[3], c[4], c[5]])
        } else {
            None
        };
        Some(CollisionInfo {
            model_a,
            model_b,
            shape_a,
            shape_b,
            vp_a: Vec3::new(d[0], d[1], d[2]),
            vp_b: Vec3::new(d[3], d[4], d[5]),
            vn: Vec3::new(d[6], d[7], d[8]),
            distance: d[9],
            eff_radius: d[10],
            reaction_cache,
        })
    });
    match info {
        Some(info) if info.is_valid() => {
            INFO.set(info);
            true
        }
        _ => false,
    }
}

/// `ChCollisionInfo(other, swap)` applied to the record.
#[no_mangle]
pub extern "C" fn collision_info_copy(swap: bool) {
    INFO.with_borrow_mut(|info| *info = info.copied(swap));
}

/// `SwapModels`.
#[no_mangle]
pub extern "C" fn collision_info_swap() {
    INFO.with_borrow_mut(CollisionInfo::swap_models);
}

/// The record (16 values) followed by the six cached reactions, if any.
#[no_mangle]
pub extern "C" fn collision_info_state() -> usize {
    let info = INFO.with_borrow(|info| *info);
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend([info.model_a, info.model_b, info.shape_a, info.shape_b].map(number));
        for v in [info.vp_a, info.vp_b, info.vn] {
            data.extend([v.x, v.y, v.z]);
        }
        data.extend([
            info.distance,
            info.eff_radius,
            f64::from(u8::from(info.reaction_cache.is_some())),
        ]);
        if let Some(cache) = info.reaction_cache {
            data.extend(cache.map(f64::from));
        }
        data.len()
    })
}

/// `SetDefaultEffectiveCurvatureRadius` in meters. False, with the default
/// kept, unless positive and finite.
#[no_mangle]
pub extern "C" fn collision_info_set_default_radius(radius: f64) -> bool {
    CollisionInfo::set_default_effective_curvature_radius(radius)
}

/// `GetDefaultEffectiveCurvatureRadius` in meters.
#[no_mangle]
pub extern "C" fn collision_info_default_radius() -> f64 {
    CollisionInfo::default_effective_curvature_radius()
}
