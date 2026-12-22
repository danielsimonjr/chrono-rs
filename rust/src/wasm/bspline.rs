//! One validated knot vector per WebAssembly instance.
use super::geometry::DATA;
use crate::bspline::{uniform_knots, Basis};
use std::cell::RefCell;

thread_local! {
    static BASIS: RefCell<Option<Basis>> = const { RefCell::new(None) };
}

/// Consume the knots in mesh_values. An empty input requests clamped uniform knots.
#[no_mangle]
pub extern "C" fn bspline_basis_init(degree: usize, count: usize) -> bool {
    let knots = DATA.with_borrow_mut(|v| (!v.is_empty()).then(|| std::mem::take(v)));
    let Some(basis) = Basis::new(degree, count, knots) else {
        return false;
    };
    BASIS.with(|slot| slot.replace(Some(basis)));
    true
}

/// Output the first control index and local derivative rows in row-major order.
#[no_mangle]
pub extern "C" fn bspline_basis_evaluate(u: f64, derivatives: usize) -> usize {
    let result = BASIS.with_borrow(|slot| slot.as_ref()?.evaluate(u, derivatives));
    let Some((first, rows)) = result else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.push(first as f64);
        data.extend(rows.into_iter().flatten());
        data.len()
    })
}

/// ChBasisToolsNurbs: consume one weight per control from mesh_values and
/// output the first control index and the rational rows, as evaluate.
#[no_mangle]
pub extern "C" fn bspline_basis_rational(u: f64, derivatives: usize) -> usize {
    let weights = DATA.with_borrow_mut(std::mem::take);
    let result = BASIS.with_borrow(|slot| slot.as_ref()?.rational(u, &weights, derivatives));
    let Some((first, rows)) = result else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.push(first as f64);
        data.extend(rows.into_iter().flatten());
        data.len()
    })
}

/// ComputeKnotUniformMultipleEnds (`clamped`) or ComputeKnotUniform.
#[no_mangle]
pub extern "C" fn bspline_uniform_knots(
    count: usize,
    degree: usize,
    clamped: bool,
    start: f64,
    end: f64,
) -> usize {
    let Some(knots) = uniform_knots(count, degree, clamped, [start, end]) else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        *data = knots;
        data.len()
    })
}
