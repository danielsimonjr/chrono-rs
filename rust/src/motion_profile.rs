//! Scalar profiles from ChFunctionConstAcc and ChFunctionFillet3.
//! Samples contain the value, velocity, acceleration and jerk. Invalid
//! inputs and non-finite results produce four NaNs as in [crate::functions].

use crate::functions::{constant, Sample};

const INVALID: Sample = [f64::NAN; 4];

fn finite(sample: Sample) -> Sample {
    if sample.into_iter().all(f64::is_finite) {
        sample
    } else {
        INVALID
    }
}

/// Two constant acceleration ramps with an optional cruise interval.
/// The fractional times satisfy `0 < accel_end <= decel_start <= 1`.
/// Chrono assigns both transition instants to the cruise interval, even
/// when braking starts at the final instant. Duration must be positive.
pub fn const_acc(
    x: f64,
    displacement: f64,
    accel_end: f64,
    decel_start: f64,
    duration: f64,
) -> Sample {
    if ![x, displacement, accel_end, decel_start, duration]
        .into_iter()
        .all(f64::is_finite)
        || duration <= 0.
        || accel_end <= 0.
        || accel_end > decel_start
        || decel_start > 1.
    {
        return INVALID;
    }
    if x <= 0. {
        return constant(0.);
    }
    let a = accel_end * duration;
    let b = decel_start * duration;
    let span = duration - a + b;
    if x >= duration {
        let speed = if x == b { 2. * displacement / span } else { 0. };
        return finite([displacement, speed, 0., 0.]);
    }
    let up = 2. * displacement / (a * span);
    if x < a {
        return finite([0.5 * up * x * x, up * x, up, 0.]);
    }
    let speed = up * a;
    let position = speed * (x - 0.5 * a);
    if x <= b {
        return finite([position, speed, 0., 0.]);
    }
    let down = 2. * displacement / ((duration - b) * span);
    let t = x - b;
    finite([position - 0.5 * down * (t * t), speed - down * t, -down, 0.])
}

/// Cubic Hermite fillet on `[0, width]` for a positive width. The supplied
/// slopes are interior limits. At and beyond either endpoint Chrono returns
/// the corresponding constant value with all derivatives zero.
pub fn fillet3(x: f64, width: f64, start: f64, end: f64, start_der: f64, end_der: f64) -> Sample {
    if ![x, width, start, end, start_der, end_der]
        .into_iter()
        .all(f64::is_finite)
        || width <= 0.
    {
        return INVALID;
    }
    if x <= 0. {
        return constant(start);
    }
    if x >= width {
        return constant(end);
    }
    // Solve the four endpoint conditions analytically in normalized time.
    let t = x / width;
    let delta = end - start;
    let c = width * start_der;
    let d = width * end_der;
    let a = c + d - 2. * delta;
    let b = 3. * delta - 2. * c - d;
    finite([
        ((a * t + b) * t + c) * t + start,
        ((3. * a * t + 2. * b) * t + c) / width,
        (6. * a * t + 2. * b) / width / width,
        6. * a / width / width / width,
    ])
}
