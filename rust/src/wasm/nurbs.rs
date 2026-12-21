//! One immutable rational curve per Wasm instance.
use super::geometry::DATA;
use crate::{math::Vec3, nurbs::Nurbs};
use std::cell::RefCell;

thread_local! {
    static CURVE: RefCell<Option<Nurbs>> = const { RefCell::new(None) };
}

// Packed control point triples, optional knot vector, optional weights.
fn decode(data: &[f64], degree: usize, count: usize, knots: bool, weights: bool) -> Option<Nurbs> {
    if !(1..=128).contains(&degree) || !(degree + 1..=1_000_000).contains(&count) {
        return None;
    }
    let (xyz, rest) = data.split_at_checked(3 * count)?;
    let (k, w) = rest.split_at_checked(if knots { count + degree + 1 } else { 0 })?;
    if w.len() != if weights { count } else { 0 } {
        return None;
    }
    let points = xyz
        .as_chunks::<3>()
        .0
        .iter()
        .map(|&[x, y, z]| Vec3::new(x, y, z))
        .collect();
    Nurbs::new(
        degree,
        points,
        knots.then(|| k.to_vec()),
        weights.then(|| w.to_vec()),
    )
}

#[no_mangle]
pub extern "C" fn nurbs_new(degree: usize, count: usize, knots: bool, weights: bool) -> bool {
    let Some(curve) = DATA.with_borrow(|data| decode(data, degree, count, knots, weights)) else {
        return false;
    };
    CURVE.set(Some(curve));
    true
}

#[no_mangle]
pub extern "C" fn nurbs_sample(t: f64, tangent: bool) -> usize {
    let value = CURVE.with_borrow(|curve| {
        let curve = curve.as_ref()?;
        if tangent {
            curve.tangent(t)
        } else {
            curve.evaluate(t)
        }
    });
    let Some(v) = value else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend([v.x, v.y, v.z]);
        data.len()
    })
}

#[no_mangle]
pub extern "C" fn nurbs_length() -> f64 {
    CURVE
        .with_borrow(|curve| curve.as_ref().and_then(Nurbs::arc_length))
        .unwrap_or(f64::NAN)
}
