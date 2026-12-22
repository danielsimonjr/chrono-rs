//! Exports for `rust/src/filters.rs` and `rust/src/shock.rs`.
//! One instance of each family lives in the Wasm module. A nonfinite result
//! is reported as NaN; the JavaScript wrapper turns it into a RangeError.

use super::geometry::DATA;
use crate::{
    filters::{
        moving_average, AbsorbedPowerVertical, AvTransition, Butterworth, DerivativeFilter,
        IntegralFilter, MotionFilterSecondOrder, MotionFilterThirdOrder, Pd1Filter, Pdt1Filter,
        Pt1Filter, Response, RunningAverage, UpwardStep,
    },
    shock::{weight_vertical, HorizontalWeighting, ShockLogger},
    vibration::{Filter as Iso, Weighting},
};
use std::cell::RefCell;

enum Any {
    Integral(IntegralFilter),
    Derivative(DerivativeFilter),
    Pt1(Pt1Filter),
    Pd1(Pd1Filter),
    Pdt1(Pdt1Filter),
    Butterworth(Box<Butterworth>),
    Transition(Box<AvTransition>),
    Upward(Box<UpwardStep>),
    Power(AbsorbedPowerVertical),
    Weighting(Box<Iso>),
    Horizontal(HorizontalWeighting),
}

thread_local! {
    static FILTER: RefCell<Option<Any>> = const { RefCell::new(None) };
    static AVERAGE: RefCell<Option<RunningAverage>> = const { RefCell::new(None) };
    static SECOND: RefCell<Option<MotionFilterSecondOrder>> = const { RefCell::new(None) };
    static THIRD: RefCell<Option<MotionFilterThirdOrder>> = const { RefCell::new(None) };
    static SHOCK: RefCell<Option<ShockLogger>> = const { RefCell::new(None) };
}

/// Kinds: 0 integral (step, Ti), 1 derivative (step, Td), 2 PT1 (step, T1, K),
/// 3 PD1 (step, Td1, K), 4 PDT1 (step, Td1, T1, Kp), 5 Butterworth low pass and
/// 6 high pass (step, poles, fc), 7 Wk, 8 Wd, 9 Wf (step), 10 absorbed power
/// (step), 11 transition (step, f4, Q4), 12 transition (step, f3, f4, Q4),
/// 13 upward step (step, f5, f6, Q5, Q6), 14 ISO 2631-5 Wxy.
#[no_mangle]
pub extern "C" fn filter_init(kind: u32, a: f64, b: f64, c: f64, d: f64, e: f64) -> bool {
    let weighting = |w| Iso::new(w, a).map(|f| Any::Weighting(Box::new(f)));
    let butterworth =
        |r| Butterworth::new(r, b as u32, a, c).map(|f| Any::Butterworth(Box::new(f)));
    let poles_valid = b.fract() == 0. && (0. ..=1000.).contains(&b);
    let filter = match kind {
        0 => IntegralFilter::new(a, b).map(Any::Integral),
        1 => DerivativeFilter::new(a, b).map(Any::Derivative),
        2 => Pt1Filter::new(a, b, c).map(Any::Pt1),
        3 => Pd1Filter::new(a, b, c).map(Any::Pd1),
        4 => Pdt1Filter::new(a, b, c, d).map(Any::Pdt1),
        5 if poles_valid => butterworth(Response::Lowpass),
        6 if poles_valid => butterworth(Response::Highpass),
        7 => weighting(Weighting::Wk),
        8 => weighting(Weighting::Wd),
        9 => weighting(Weighting::Wf),
        10 => AbsorbedPowerVertical::new(a).map(Any::Power),
        11 => AvTransition::new(a, b, c).map(|f| Any::Transition(Box::new(f))),
        12 => AvTransition::with_f3(a, b, c, d).map(|f| Any::Transition(Box::new(f))),
        13 => UpwardStep::new(a, b, c, d, e).map(|f| Any::Upward(Box::new(f))),
        14 => Some(Any::Horizontal(HorizontalWeighting::new())),
        _ => None,
    };
    let ok = filter.is_some();
    if ok {
        FILTER.set(filter);
    }
    ok
}

#[no_mangle]
pub extern "C" fn filter_step(u: f64) -> f64 {
    FILTER.with_borrow_mut(|f| match f {
        Some(Any::Integral(f)) => f.filter(u),
        Some(Any::Derivative(f)) => f.filter(u),
        Some(Any::Pt1(f)) => f.filter(u),
        Some(Any::Pd1(f)) => f.filter(u),
        Some(Any::Pdt1(f)) => f.filter(u),
        Some(Any::Butterworth(f)) => f.filter(u),
        Some(Any::Transition(f)) => f.filter(u),
        Some(Any::Upward(f)) => f.filter(u),
        Some(Any::Power(f)) => f.filter(u),
        Some(Any::Weighting(f)) => f.filter(u),
        Some(Any::Horizontal(f)) => f.filter(u),
        None => f64::NAN,
    })
}

#[no_mangle]
pub extern "C" fn filter_reset() -> bool {
    FILTER.with_borrow_mut(|f| {
        match f {
            Some(Any::Integral(f)) => f.reset(),
            Some(Any::Derivative(f)) => f.reset(),
            Some(Any::Pt1(f)) => f.reset(),
            Some(Any::Pd1(f)) => f.reset(),
            Some(Any::Pdt1(f)) => f.reset(),
            Some(Any::Butterworth(f)) => f.reset(),
            Some(Any::Transition(f)) => f.reset(),
            Some(Any::Upward(f)) => f.reset(),
            Some(Any::Power(f)) => f.reset(),
            Some(Any::Weighting(f)) => f.reset(),
            Some(Any::Horizontal(f)) => f.reset(),
            None => return false,
        }
        true
    })
}

#[no_mangle]
pub extern "C" fn running_average_init(span: f64) -> bool {
    let valid = span.fract() == 0. && (1. ..=1e7).contains(&span);
    let average = valid.then(|| RunningAverage::new(span as usize)).flatten();
    let ok = average.is_some();
    if ok {
        AVERAGE.set(average);
    }
    ok
}

#[no_mangle]
pub extern "C" fn running_average_add(value: f64) -> f64 {
    AVERAGE.with_borrow_mut(|a| a.as_mut().map_or(f64::NAN, |a| a.add(value)))
}

#[no_mangle]
pub extern "C" fn running_average_std() -> f64 {
    AVERAGE.with_borrow(|a| a.as_ref().map_or(f64::NAN, RunningAverage::std_dev))
}

#[no_mangle]
pub extern "C" fn running_average_reset() -> bool {
    AVERAGE.with_borrow_mut(|a| a.as_mut().map(RunningAverage::reset).is_some())
}

/// DATA holds the series on entry and the average on return.
#[no_mangle]
pub extern "C" fn moving_average_run(half_span: f64) -> usize {
    if half_span.fract() != 0. || !(0. ..=1e9).contains(&half_span) {
        return 0;
    }
    DATA.with_borrow_mut(|v| {
        let Some(out) = moving_average(v, half_span as usize) else {
            return 0;
        };
        *v = out;
        v.len()
    })
}

/// DATA holds the series on entry and the weighted series on return.
#[no_mangle]
pub extern "C" fn weight_vertical_run() -> usize {
    DATA.with_borrow_mut(|v| {
        let Some(out) = weight_vertical(v) else {
            return 0;
        };
        *v = out;
        v.len()
    })
}

/// Order 2 ignores `jmax`.
#[no_mangle]
pub extern "C" fn motion_filter_init(
    order: u32,
    vmax: f64,
    amax: f64,
    jmax: f64,
    step: f64,
) -> bool {
    SECOND.set(None);
    THIRD.set(None);
    match order {
        2 => {
            let f = MotionFilterSecondOrder::new(vmax, amax, step);
            let ok = f.is_some();
            SECOND.set(f);
            ok
        }
        3 => {
            let f = MotionFilterThirdOrder::new(vmax, amax, jmax, step);
            let ok = f.is_some();
            THIRD.set(f);
            ok
        }
        _ => false,
    }
}

/// Returns the number of values written: position, velocity, acceleration
/// and jerk (zero for the second-order filter). Zero means a rejected input.
#[no_mangle]
pub extern "C" fn motion_filter_step(position: f64, velocity: f64, acceleration: f64) -> usize {
    let state = SECOND
        .with_borrow_mut(|f| {
            let f = f.as_mut()?;
            f.filter(position, velocity)?;
            let s = f.state();
            Some([s.position, s.velocity, s.acceleration, 0.])
        })
        .or_else(|| {
            THIRD.with_borrow_mut(|f| {
                let f = f.as_mut()?;
                f.filter(position, velocity, acceleration)?;
                let s = f.state();
                Some([s.position, s.velocity, s.acceleration, f.jerk()])
            })
        });
    let Some(state) = state else {
        return 0;
    };
    DATA.with_borrow_mut(|v| {
        v.clear();
        v.extend(state);
        v.len()
    })
}

#[no_mangle]
pub extern "C" fn motion_filter_reset() -> bool {
    SECOND.with_borrow_mut(|f| f.as_mut().map(MotionFilterSecondOrder::reset).is_some())
        || THIRD.with_borrow_mut(|f| f.as_mut().map(MotionFilterThirdOrder::reset).is_some())
}

#[no_mangle]
pub extern "C" fn shock_init(step: f64) -> bool {
    let logger = ShockLogger::new(step);
    let ok = logger.is_some();
    if ok {
        SHOCK.set(logger);
    }
    ok
}

#[no_mangle]
pub extern "C" fn shock_add(x: f64, y: f64, z: f64) -> bool {
    SHOCK.with_borrow_mut(|s| s.as_mut().is_some_and(|s| s.add([x, y, z]).is_some()))
}

#[no_mangle]
pub extern "C" fn shock_reset() -> bool {
    SHOCK.with_borrow_mut(|s| s.as_mut().map(ShockLogger::reset).is_some())
}

#[no_mangle]
pub extern "C" fn shock_duration() -> f64 {
    SHOCK.with_borrow(|s| s.as_ref().map_or(f64::NAN, ShockLogger::duration))
}

#[no_mangle]
pub extern "C" fn shock_se() -> f64 {
    SHOCK.with_borrow(|s| s.as_ref().map_or(f64::NAN, ShockLogger::se))
}

#[no_mangle]
pub extern "C" fn shock_legacy_az() -> f64 {
    SHOCK.with_borrow(|s| s.as_ref().map_or(f64::NAN, ShockLogger::legacy_az))
}

/// The weighted x, y and z series, concatenated, in DATA. Returns the
/// total count, or zero when nothing has been logged for one 160 Hz interval.
#[no_mangle]
pub extern "C" fn shock_weighted() -> usize {
    let Some([x, y, z]) = SHOCK.with_borrow(|s| s.as_ref()?.weighted()) else {
        return 0;
    };
    DATA.with_borrow_mut(|v| {
        v.clear();
        v.extend(x.iter().chain(&y).chain(&z));
        v.len()
    })
}
