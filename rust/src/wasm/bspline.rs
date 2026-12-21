//! One validated knot vector per WebAssembly instance.
use super::geometry::DATA;
use crate::bspline::Basis;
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
