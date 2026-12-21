//! The JS host owns the callbacks. Rust supplies their argument transforms,
//! scalar operations and the same finite-difference stencil as native code.
use super::geometry::DATA;
use crate::{function_operator::Operator, functions::difference};
use std::cell::Cell;

fn operation(code: u32, a: f64, b: f64, c: f64) -> Option<Operator> {
    Some(match code {
        0 => Operator::Add,
        1 => Operator::Sub,
        2 => Operator::Mul,
        3 => Operator::Div,
        4 => Operator::Pow,
        5 => Operator::Max,
        6 => Operator::Min,
        7 => Operator::Modulo,
        8 => Operator::Abs,
        9 => Operator::Compose,
        10 => Operator::Mirror { axis: a },
        11 => Operator::Repeat {
            start: a,
            width: b,
            shift: c,
        },
        12 => Operator::Derivative,
        _ => return None,
    })
}

#[no_mangle]
pub extern "C" fn operator_argument(code: u32, x: f64, second: f64, a: f64, b: f64, c: f64) -> f64 {
    operation(code, a, b, c).map_or(f64::NAN, |op| op.argument(x, second))
}

#[no_mangle]
pub extern "C" fn operator_combine(code: u32, a: f64, b: f64) -> f64 {
    operation(code, 0., 1., 0.).map_or(f64::NAN, |op| op.combine(a, b))
}

// Replay the exact traversal of forward_derivative twice, first to gather
// coordinates, then to reduce the corresponding user-supplied values.
#[no_mangle]
pub extern "C" fn operator_points(x: f64, order: usize) -> usize {
    if !x.is_finite() || !(1..=3).contains(&order) {
        return 0;
    }
    DATA.with(|data| {
        data.borrow_mut().clear();
        difference(
            &|t| {
                data.borrow_mut().push(t);
                0.
            },
            x,
            order,
        );
        data.borrow().len()
    })
}

#[no_mangle]
pub extern "C" fn operator_difference(x: f64, order: usize) -> f64 {
    DATA.with_borrow(|data| {
        if !(1..=3).contains(&order) || data.len() != 3usize.pow(order as u32) || !x.is_finite() {
            return f64::NAN;
        }
        let i = Cell::new(0);
        difference(
            &|_| {
                let j = i.get();
                i.set(j + 1);
                data[j]
            },
            x,
            order,
        )
    })
}
