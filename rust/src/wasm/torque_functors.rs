//! The rotational torque functors of ChForceFunctors for JavaScript, held
//! in a registry of at most 256 functors.
use super::geometry::INPUT;
use crate::torque_functors::TorqueFunctor;
use std::cell::RefCell;

const MAX_FUNCTORS: usize = 256;
/// Most table points of all functors together. A full table writes a JSON
/// text of about 5 MB, so one call stays far below 96 MiB.
const MAX_POINTS: usize = 100_000;

fn points(f: &TorqueFunctor) -> usize {
    match f {
        TorqueFunctor::NonlinearSpring { k, .. } => k.table().len(),
        TorqueFunctor::NonlinearDamper { c } => c.table().len(),
        TorqueFunctor::NonlinearSpringDamper { k, c, .. } => k.table().len() + c.table().len(),
        _ => 0,
    }
}

thread_local! {
    static FUNCTORS: RefCell<Vec<TorqueFunctor>> = const { RefCell::new(Vec::new()) };
}

/// Creates functor `kind` (0 linear spring, 1 nonlinear spring, 2 linear
/// damper, 3 nonlinear damper, 4 linear and 5 nonlinear spring-damper)
/// with coefficients k and c and preload p where it has them; tables start
/// empty. Returns the handle, or `u32::MAX` when refused.
#[no_mangle]
pub extern "C" fn torque_functor_create(kind: u32, k: f64, c: f64, p: f64) -> u32 {
    let functor = match kind {
        0 => TorqueFunctor::linear_spring(k, p),
        1 => TorqueFunctor::nonlinear_spring(&[], p),
        2 => TorqueFunctor::linear_damper(c),
        3 => TorqueFunctor::nonlinear_damper(&[]),
        4 => TorqueFunctor::linear_spring_damper(k, c, p),
        5 => TorqueFunctor::nonlinear_spring_damper(&[], &[], p),
        _ => None,
    };
    let Some(functor) = functor else {
        return u32::MAX;
    };
    FUNCTORS.with_borrow_mut(|all| {
        if all.len() >= MAX_FUNCTORS {
            return u32::MAX;
        }
        all.push(functor);
        all.len() as u32 - 1
    })
}

/// Removes every functor.
#[no_mangle]
pub extern "C" fn torque_functor_clear() {
    FUNCTORS.with_borrow_mut(Vec::clear);
}

/// Sets field 0 SetSpringCoefficient, 1 SetDampingCoefficient or
/// 2 SetPreload. Returns 1, or 0 with the functor unchanged.
#[no_mangle]
pub extern "C" fn torque_functor_set(handle: u32, field: u32, value: f64) -> u32 {
    FUNCTORS.with_borrow_mut(|all| {
        let Some(f) = all.get_mut(handle as usize) else {
            return 0;
        };
        match field {
            0 => f.set_spring_coefficient(value),
            1 => f.set_damping_coefficient(value),
            2 => f.set_preload(value),
            _ => None,
        }
        .is_some() as u32
    })
}

/// add_pointK (`which` 0) or add_pointC (1). Returns 1, or 0 with the
/// functor unchanged, also when the tables of all functors hold 100,000
/// points.
#[no_mangle]
pub extern "C" fn torque_functor_add_point(handle: u32, which: u32, x: f64, y: f64) -> u32 {
    FUNCTORS.with_borrow_mut(|all| {
        if all.iter().map(points).sum::<usize>() >= MAX_POINTS {
            return 0;
        }
        let Some(f) = all.get_mut(handle as usize) else {
            return 0;
        };
        match which {
            0 => f.add_point_k(x, y),
            1 => f.add_point_c(x, y),
            _ => None,
        }
        .is_some() as u32
    })
}

/// evaluate(time, rest_angle, angle, vel); NaN for an unknown handle.
#[no_mangle]
pub extern "C" fn torque_functor_evaluate(
    handle: u32,
    time: f64,
    rest_angle: f64,
    angle: f64,
    vel: f64,
) -> f64 {
    FUNCTORS.with_borrow(|all| {
        all.get(handle as usize)
            .map_or(f64::NAN, |f| f.evaluate(time, rest_angle, angle, vel))
    })
}

/// Copies exportJSON to the input buffer and returns its length; 0 for an
/// unknown handle.
#[no_mangle]
pub extern "C" fn torque_functor_json(handle: u32) -> usize {
    let Some(text) =
        FUNCTORS.with_borrow(|all| all.get(handle as usize).map(TorqueFunctor::export_json))
    else {
        return 0;
    };
    let n = text.len();
    INPUT.with(|p| p.replace(text.into_bytes()));
    n
}
