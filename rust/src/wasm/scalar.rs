//! Standalone scalar functions. Each call returns a value and three derivatives.
use super::geometry::DATA;
use crate::functions::{self, Interpolator};
use std::cell::RefCell;

thread_local! {
    static TABLE: RefCell<Option<Interpolator>> = const { RefCell::new(None) };
}

/// Validate the entire table before changing the current interpolator.
#[no_mangle]
pub extern "C" fn scalar_table(extrapolate: bool) -> bool {
    let table = DATA.with_borrow(|data| {
        let (pairs, rest) = data.as_chunks::<2>();
        if !rest.is_empty() || pairs.len() > 1_000_000 {
            return None;
        }
        Interpolator::new(pairs.iter().map(|&[x, y]| (x, y)).collect(), extrapolate)
    });
    let Some(table) = table else {
        return false;
    };
    TABLE.set(Some(table));
    true
}

#[no_mangle]
pub extern "C" fn scalar_sample(kind: u32, x: f64, a: f64, b: f64, c: f64, d: f64) -> usize {
    let result = match kind {
        0 => functions::constant(x),
        1 => functions::ramp(x, a, b),
        2 => functions::sine(x, a, b, c, d),
        3 => DATA.with_borrow(|data| functions::polynomial(x, data)),
        4 => functions::poly23(x, a, b, c),
        5 => functions::poly345(x, a, b),
        6 => functions::cycloidal(x, a, b),
        7 => functions::sine_step(x, a, b, c, d),
        8 => {
            let Some(sample) = TABLE.with_borrow(|slot| slot.as_ref().map(|table| table.sample(x)))
            else {
                return 0;
            };
            sample
        }
        9 => DATA.with_borrow(|data| functions::chrono_polynomial(x, data)),
        _ => return 0,
    };
    if !result.iter().all(|v| v.is_finite()) {
        return 0;
    }
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend(result);
        result.len()
    })
}
