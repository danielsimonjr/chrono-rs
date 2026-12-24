//! One retained cubic spline per Wasm instance.
use super::geometry::DATA;
use crate::cubic_spline::{Boundary, CubicSpline};
use std::cell::RefCell;

thread_local! {
    static SPLINE: RefCell<Option<CubicSpline>> = const { RefCell::new(None) };
}

fn boundary(code: u32, value: f64) -> Option<Boundary> {
    match code {
        0 if value == 0. => Some(Boundary::Default),
        1 => Some(Boundary::First(value)),
        2 => Some(Boundary::Second(value)),
        _ => None,
    }
}

// DATA: all knots followed by all samples. Failure preserves the old spline.
#[no_mangle]
pub extern "C" fn cubic_spline_new(
    n: usize,
    left: u32,
    a: f64,
    right: u32,
    b: f64,
    independent: u32,
) -> bool {
    let spline = DATA.with_borrow(|data| {
        if !(2..=100_000).contains(&n) || data.len() != 2 * n {
            return None;
        }
        let (t, y) = data.split_at(n);
        let (left, right) = (boundary(left, a)?, boundary(right, b)?);
        match independent {
            0 => CubicSpline::with_boundaries(t, y, left, right),
            1 => CubicSpline::with_independent_boundaries(t, y, left, right),
            _ => None,
        }
    });
    let Some(model) = spline else { return false };
    SPLINE.with(|slot| slot.replace(Some(model)));
    true
}

#[no_mangle]
pub extern "C" fn cubic_spline_evaluate(t: f64) -> usize {
    let Some(result) = SPLINE.with_borrow(|slot| slot.as_ref()?.evaluate(t)) else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend(result);
        data.len()
    })
}

/// Update one endpoint, 0 for the left and 1 for the right. Only the
/// default left condition can have an observable unused parameter.
#[no_mangle]
pub extern "C" fn cubic_spline_set_bc(side: u32, code: u32, value: f64) -> bool {
    if !value.is_finite() {
        return false;
    }
    SPLINE.with_borrow_mut(|slot| {
        let Some(spline) = slot else { return false };
        if side == 0 && code == 0 {
            return spline.set_left_default(value).is_some();
        }
        let Some(condition) = boundary(code, if code == 0 { 0. } else { value }) else {
            return false;
        };
        match side {
            0 => spline.set_left_bc(condition),
            1 => spline.set_right_bc(condition),
            _ => None,
        }
        .is_some()
    })
}
