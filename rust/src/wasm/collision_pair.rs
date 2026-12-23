//! `ChCollisionPair`: one record kept between calls. Geometry indices are
//! given as numbers, -1 for none. `collision_pair_state` writes 14 values:
//! geo1, geo2, p1, p2, normal, norm_dist, just_intersection, has cache.
use super::geometry::DATA;
use crate::collision::CollisionPair;
use crate::math::Vec3;
use std::cell::RefCell;

thread_local! {
    static PAIR: RefCell<CollisionPair> = RefCell::new(CollisionPair::default());
}

fn geometry(x: f64) -> Option<Option<usize>> {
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

/// `ChCollisionPair()`.
#[no_mangle]
pub extern "C" fn collision_pair_reset() {
    PAIR.set(CollisionPair::default());
}

/// `ChCollisionPair(mgeo1, mgeo2)`. False, with the record kept, for an
/// invalid geometry index.
#[no_mangle]
pub extern "C" fn collision_pair_intersection(geo1: f64, geo2: f64) -> bool {
    let (Some(a), Some(b)) = (geometry(geo1), geometry(geo2)) else {
        return false;
    };
    PAIR.set(CollisionPair::intersection(a, b));
    true
}

/// `Set`: p1, p2 and the normal follow in DATA (9 values), then the six
/// cached reactions when `cached` is true.
#[no_mangle]
pub extern "C" fn collision_pair_set(geo1: f64, geo2: f64, cached: bool) -> bool {
    let (Some(a), Some(b)) = (geometry(geo1), geometry(geo2)) else {
        return false;
    };
    DATA.with_borrow(|data| {
        if data.len() != if cached { 15 } else { 9 } {
            return false;
        }
        let p1 = Vec3::new(data[0], data[1], data[2]);
        let p2 = Vec3::new(data[3], data[4], data[5]);
        let normal = [data[6], data[7], data[8]];
        // ChVector3f and float arrays: reject values a float cannot hold.
        let float = |x: f64| (x as f32).is_finite().then_some(x as f32);
        let Some(normal) = normal.map(float).into_iter().collect::<Option<Vec<_>>>() else {
            return false;
        };
        let cache = if cached {
            match data[9..15]
                .iter()
                .map(|&x| float(x))
                .collect::<Option<Vec<_>>>()
            {
                Some(c) => Some([c[0], c[1], c[2], c[3], c[4], c[5]]),
                None => return false,
            }
        } else {
            None
        };
        PAIR.with_borrow_mut(|pair| {
            pair.set(a, b, p1, p2, [normal[0], normal[1], normal[2]], cache)
        })
    })
}

/// `SwapGeometries`.
#[no_mangle]
pub extern "C" fn collision_pair_swap() {
    PAIR.with_borrow_mut(CollisionPair::swap_geometries);
}

/// `CacheFetchSpeedSolutionFromManifold` (`position` false) or
/// `CacheFetchPositionSolutionFromManifold`: 3 values N, U, V, or 0 without a cache.
#[no_mangle]
pub extern "C" fn collision_pair_fetch(position: bool) -> usize {
    let values = PAIR.with_borrow(|pair| {
        if position {
            pair.cache_fetch_position()
        } else {
            pair.cache_fetch_speed()
        }
    });
    let Some(values) = values else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend(values.map(f64::from));
        data.len()
    })
}

/// `CacheStoreSpeedSolutionIntoManifold` (`position` false) or
/// `CacheStorePositionSolutionIntoManifold`. False without a cache or for a
/// value a float cannot hold.
#[no_mangle]
pub extern "C" fn collision_pair_store(position: bool, n: f64, u: f64, v: f64) -> bool {
    let reactions = [n, u, v].map(|x| x as f32);
    if [n, u, v].iter().any(|x| !x.is_finite()) || reactions.iter().any(|x| !x.is_finite()) {
        return false;
    }
    PAIR.with_borrow_mut(|pair| {
        if position {
            pair.cache_store_position(reactions)
        } else {
            pair.cache_store_speed(reactions)
        }
    })
}

/// The record (14 values) followed by the six cached reactions, if any.
#[no_mangle]
pub extern "C" fn collision_pair_state() -> usize {
    let pair = PAIR.with_borrow(|pair| *pair);
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend([number(pair.geo1), number(pair.geo2)]);
        data.extend([
            pair.p1.x, pair.p1.y, pair.p1.z, pair.p2.x, pair.p2.y, pair.p2.z,
        ]);
        data.extend(pair.normal.map(f64::from));
        data.extend([
            pair.norm_dist,
            f64::from(u8::from(pair.just_intersection)),
            f64::from(u8::from(pair.reactions_cache.is_some())),
        ]);
        if let Some(cache) = pair.reactions_cache {
            data.extend(cache.map(f64::from));
        }
        data.len()
    })
}
