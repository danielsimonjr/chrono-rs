//! One constant-jerk motion per Wasm instance.
use super::geometry::DATA;
use crate::constant_jerk::ConstantJerk;
use std::cell::Cell;

thread_local! {
    static PROFILE: Cell<Option<ConstantJerk>> = const {Cell::new(None)};
}

/// Output six phase times, three limits and three reached values.
#[no_mangle]
pub extern "C" fn constant_jerk_setup(
    mode: u32,
    q0: f64,
    q1: f64,
    v0: f64,
    v1: f64,
    a: f64,
    b: f64,
    c: f64,
) -> usize {
    let profile = match mode {
        0 => ConstantJerk::prescribed(q0, q1, v0, v1, a, b, c),
        1 => ConstantJerk::limited(q0, q1, v0, v1, a, b, c),
        _ => None,
    };
    let Some(profile) = profile else {
        return 0;
    };
    PROFILE.set(Some(profile));
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend(profile.times());
        data.extend(profile.limits());
        data.extend(profile.reached());
        data.len()
    })
}

#[no_mangle]
pub extern "C" fn constant_jerk_sample(t: f64) -> usize {
    let Some(profile) = PROFILE.get() else {
        return 0;
    };
    let values = profile.sample(t);
    if !values.iter().all(|x| x.is_finite()) {
        return 0;
    }
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend(values);
        data.len()
    })
}
