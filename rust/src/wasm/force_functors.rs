//! The translational force functors of ChForceFunctors for JavaScript, held
//! in a registry of at most 256 functors.
use super::{any_geometry, geometry::DATA};
use crate::force_functors::ForceFunctor;
use std::cell::RefCell;

const MAX_FUNCTORS: usize = 256;
/// Most numbers in the tables of all functors together. The JSON text of a
/// full table has about 5 MB, so one call stays far below 96 MiB.
const MAX_NUMBERS: usize = 200_000;

thread_local! {
    /// The functors with the numbers that each holds in its tables, and one
    /// more.
    static FUNCTORS: RefCell<Vec<(ForceFunctor, usize)>> = const { RefCell::new(Vec::new()) };
}

/// Take `n` pairs from the front of the values.
fn pairs(values: &mut &[f64], n: usize) -> Option<Vec<[f64; 2]>> {
    let (head, rest) = values.split_at_checked(n.checked_mul(2)?)?;
    *values = rest;
    Some(head.as_chunks::<2>().0.to_vec())
}

fn create(kind: u32, n: usize, m: usize, mut values: &[f64]) -> Option<ForceFunctor> {
    let rest = &mut values;
    let functor = match kind {
        1 | 3 | 6 | 7 => {
            let (&preload, tail) = rest.split_first()?;
            *rest = tail;
            match kind {
                1 => ForceFunctor::nonlinear_spring(&pairs(rest, n)?, preload),
                3 => ForceFunctor::nonlinear_damper(&pairs(rest, n)?).filter(|_| preload == 0.),
                6 => {
                    let k = pairs(rest, n)?;
                    ForceFunctor::nonlinear_spring_damper(&k, &pairs(rest, m)?, preload)
                }
                _ => {
                    let (defs, tail) = rest.split_at_checked(n)?;
                    let (vels, data) = tail.split_at_checked(m)?;
                    if data.len() != n.checked_mul(m)? || (n == 0 && m > 0) {
                        return None;
                    }
                    *rest = &[];
                    let data: Vec<_> = data.chunks(n.max(1)).map(<[f64]>::to_vec).collect();
                    ForceFunctor::map_spring_damper(defs, vels, &data, preload)
                }
            }
        }
        _ => {
            let functor = match (kind, &rest[..]) {
                (0, &[k, preload]) => ForceFunctor::linear_spring(k, preload),
                (2, &[c]) => ForceFunctor::linear_damper(c),
                (4, &[c, d, e, f]) => ForceFunctor::degressive_damper(c, d, e, f),
                (5, &[k, c, preload]) => ForceFunctor::linear_spring_damper(k, c, preload),
                _ => None,
            };
            *rest = &[];
            functor
        }
    };
    functor.filter(|_| rest.is_empty())
}

/// Make functor `kind` from the values in DATA: 0 linear spring (k, preload),
/// 1 nonlinear spring (preload, `n` points), 2 linear damper (c), 3 nonlinear
/// damper (0, `n` points), 4 degressive damper (coefficient and degressivity
/// of the compression, then of the expansion), 5 linear spring-damper
/// (k, c, preload), 6 nonlinear spring-damper (preload, `n` spring points,
/// `m` damper points), 7 map (preload, `n` deformations, `m` speeds, a row of
/// `n` forces for each speed). Returns the handle, or `u32::MAX` when refused.
#[no_mangle]
pub extern "C" fn force_functor_create(kind: u32, n: usize, m: usize) -> u32 {
    DATA.with_borrow(|values| {
        let room = FUNCTORS.with_borrow(|all| {
            let used: usize = all.iter().map(|(_, size)| size).sum();
            all.len() < MAX_FUNCTORS && used + values.len() <= MAX_NUMBERS
        });
        let Some(functor) = room.then(|| create(kind, n, m, values)).flatten() else {
            return u32::MAX;
        };
        FUNCTORS.with_borrow_mut(|all| {
            let size = functor.numbers() + 1;
            all.push((functor, size));
            all.len() as u32 - 1
        })
    })
}

/// Remove every functor.
#[no_mangle]
pub extern "C" fn force_functor_clear() {
    FUNCTORS.with_borrow_mut(Vec::clear);
}

/// One call with the values in DATA: 0 `SetSpringCoefficient`,
/// 1 `SetDampingCoefficient`, 2 `SetPreload`, 3 `add_pointK` (x, y),
/// 4 `add_pointC` (x, y), 5 `add_pointC` of the map (speed, forces),
/// 6 `set_deformations`, 7 `enable_stops` (min, max), 8 `set_stops` with
/// curves (`n` bump points, then the rebound points), 9 `set_stops` with two
/// coefficients. False with the functor unchanged when refused.
#[no_mangle]
pub extern "C" fn force_functor_apply(handle: usize, operation: u32, n: usize) -> bool {
    DATA.with_borrow(|values| {
        FUNCTORS.with_borrow_mut(|all| {
            let used: usize = all.iter().map(|(_, size)| size).sum();
            let Some((held, size)) = all.get_mut(handle) else {
                return false;
            };
            let room = MAX_NUMBERS - (used - *size);
            // Points extend a table in place; the operations 6 to 8 replace
            // or extend whole tables, so a copy shows the size after them.
            let mut copy = match operation {
                3..=5 if *size + values.len() > room => return false,
                6..=8 if values.len() > MAX_NUMBERS => return false,
                6..=8 => Some(held.clone()),
                _ => None,
            };
            let f = copy.as_mut().unwrap_or(held);
            let done = match (operation, values.as_slice()) {
                (0, &[k]) => f.set_spring_coefficient(k),
                (1, &[c]) => f.set_damping_coefficient(c),
                (2, &[preload]) => f.set_preload(preload),
                (3, &[x, y]) => f.add_point_k(x, y),
                (4, &[x, y]) => f.add_point_c(x, y),
                (5, [x, y @ ..]) => f.add_map_row(*x, y),
                (6, defs) => f.set_deformations(defs),
                (7, &[min, max]) => f.enable_stops(min, max),
                (8, points) if points.len() % 2 == 0 => {
                    let points = points.as_chunks::<2>().0;
                    points
                        .split_at_checked(n)
                        .and_then(|(bump, rebound)| f.set_stops(bump, rebound))
                }
                (9, &[bump, rebound]) => f.set_stop_coefficients(bump, rebound),
                _ => None,
            };
            if done.is_none() {
                return false;
            }
            if let Some(copy) = copy {
                let new = copy.numbers() + 1;
                if new > room {
                    return false;
                }
                (*held, *size) = (copy, new);
            } else if matches!(operation, 3..=5) {
                *size += values.len();
            }
            true
        })
    })
}

/// `evaluate(time, rest_length, length, vel)`; NaN when it has no value.
#[no_mangle]
pub extern "C" fn force_functor_evaluate(
    handle: usize,
    time: f64,
    rest_length: f64,
    length: f64,
    vel: f64,
) -> f64 {
    FUNCTORS.with_borrow(|all| {
        all.get(handle)
            .and_then(|(f, _)| f.evaluate(time, rest_length, length, vel))
            .unwrap_or(f64::NAN)
    })
}

/// `evaluate_stops(length)`; NaN for an unknown handle.
#[no_mangle]
pub extern "C" fn force_functor_stops(handle: usize, length: f64) -> f64 {
    FUNCTORS.with_borrow(|all| {
        all.get(handle)
            .map_or(f64::NAN, |(f, _)| f.evaluate_stops(length))
    })
}

/// Put a text into the byte buffer: 0 `exportJSON`, 1 `print_data`, 2 the class
/// name. Returns its length, or 0 without one.
#[no_mangle]
pub extern "C" fn force_functor_text(handle: usize, kind: u32) -> usize {
    any_geometry::output(FUNCTORS.with_borrow(|all| {
        let (f, _) = all.get(handle)?;
        match kind {
            0 => Some(f.export_json()),
            1 => f.print_data(),
            2 => Some(f.type_name().to_owned()),
            _ => None,
        }
    }))
}
