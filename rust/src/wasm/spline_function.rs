//! One scalar motion function per Wasm instance.
use super::geometry::{index, DATA};
use crate::spline_function::BSpline;
use std::cell::RefCell;

thread_local! {
    static FUNCTION: RefCell<Option<BSpline>> = const { RefCell::new(None) };
}

fn read_function(degree: usize, count: usize, mode: u32, data: &[f64]) -> Option<BSpline> {
    let width = match mode {
        0 if count <= 1_000_000 => 1,
        1 if count <= 4096 => 3,
        _ => return None,
    };
    if !(1..=128).contains(&degree) || count <= degree {
        return None;
    }
    let (input, knots) = data.split_at_checked(count * width)?;
    let knots = match knots.len() {
        0 => None,
        n if n == count + degree + 1 => Some(knots.to_vec()),
        _ => return None,
    };
    if mode == 0 {
        BSpline::new(degree, input.to_vec(), knots)
    } else {
        let mut constraints = Vec::with_capacity(count);
        for &[x, order, value] in input.as_chunks::<3>().0 {
            constraints.push((x, index(order)?, value));
        }
        BSpline::interpolate(degree, &constraints, knots)
    }
}

/// Read ordinates or interpolation triples followed by optional knots.
/// Write the resulting control ordinates, Greville abscissae and knots.
#[no_mangle]
pub extern "C" fn spline_function_create(degree: usize, count: usize, mode: u32) -> i32 {
    DATA.with_borrow_mut(|data| {
        let Some(function) = read_function(degree, count, mode, data) else {
            return -1;
        };
        data.clear();
        if data
            .try_reserve_exact(2 * count + function.knots().len())
            .is_err()
        {
            return -1;
        }
        data.extend_from_slice(function.control_points());
        data.extend(function.abscissae());
        data.extend_from_slice(function.knots());
        FUNCTION.with_borrow_mut(|slot| *slot = Some(function));
        data.len() as i32
    })
}

#[no_mangle]
pub extern "C" fn spline_function_evaluate(x: f64, order: usize) -> f64 {
    FUNCTION.with_borrow(|slot| {
        slot.as_ref()
            .and_then(|function| function.evaluate(x, order))
            .unwrap_or(f64::NAN)
    })
}
