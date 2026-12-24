//! One validated knot vector per WebAssembly instance.
use super::geometry::DATA;
use crate::bspline::{surface_basis, uniform_knots, Basis};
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

/// `surface_basis`: read the U knots, the V knots and, with `rational`, one
/// weight per control (V fastest) from mesh_values. Writes the first U and V
/// controls and the rows, or returns 0, with mesh_values unchanged, for
/// invalid input or more than 2^21 numbers.
#[no_mangle]
pub extern "C" fn bspline_surface_basis(
    degree_u: usize,
    count_u: usize,
    degree_v: usize,
    count_v: usize,
    rational: bool,
    u: f64,
    v: f64,
    derivatives: usize,
) -> usize {
    let data = DATA.with_borrow_mut(std::mem::take);
    let basis = || {
        // The knots are copied; keep both copies well below the memory limit.
        if data.len() > 1 << 21 {
            return None;
        }
        let ku = count_u.checked_add(degree_u)?.checked_add(1)?;
        let kv = count_v.checked_add(degree_v)?.checked_add(1)?;
        let grid = if rational {
            count_u.checked_mul(count_v)?
        } else {
            0
        };
        if data.len() != ku.checked_add(kv)?.checked_add(grid)? {
            return None;
        }
        let bu = Basis::new(degree_u, count_u, Some(data[..ku].to_vec()))?;
        let bv = Basis::new(degree_v, count_v, Some(data[ku..ku + kv].to_vec()))?;
        let weights = rational.then_some(&data[ku + kv..]);
        surface_basis([&bu, &bv], [u, v], weights, derivatives)
    };
    let Some(result) = basis() else {
        DATA.with_borrow_mut(|input| *input = data);
        return 0;
    };
    DATA.with_borrow_mut(|out| {
        out.clear();
        out.extend(result.first.map(|i| i as f64));
        out.extend(result.rows.into_iter().flatten());
        out.len()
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
