//! Bounded sampling and scalar statistics matching Chrono's ChFunctionBase.
//! Grids use repeated floating-point addition, so rounding can affect whether
//! the last sample lands inside the interval.

use crate::functions::Sample;

const LIMIT: usize = 1_000_000;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Statistics {
    pub count: usize,
    /// Chrono seeds the maximum with `f64::MIN_POSITIVE`, even for negative data.
    pub max: f64,
    pub min: f64,
    pub mean: f64,
    /// GetSquaredMean returns the root mean square.
    pub squared_mean: f64,
    /// Trapezoidal sum over complete steps, excluding any unsampled tail.
    pub integral: f64,
}

// SampleUpToDerN truncates the step count. The statistics loop instead tests
// the running argument against xmax after each addition.
pub(crate) fn grid(xmin: f64, xmax: f64, step: f64, table: bool) -> Option<Vec<f64>> {
    if ![xmin, xmax, step].into_iter().all(f64::is_finite) || xmin > xmax || step <= 0. {
        return None;
    }
    let mut x = xmin;
    let mut points = Vec::new();
    let count = ((xmax - xmin) / step) as usize;
    if table && count > LIMIT {
        return None;
    }
    loop {
        if (table && points.len() == count) || (!table && x > xmax) {
            return Some(points);
        }
        if points.len() == LIMIT || !x.is_finite() {
            return None;
        }
        points.push(x);
        let next = x + step;
        if next <= x {
            return None;
        }
        x = next;
    }
}

pub(crate) fn summarize(values: impl Iterator<Item = f64>, step: f64) -> Option<Statistics> {
    if !step.is_finite() || step <= 0. {
        return None;
    }
    let mut min = f64::MAX;
    let mut max = f64::MIN_POSITIVE;
    let (mut sum, mut squares, mut integral) = (0., 0., 0.);
    let mut count = 0;
    let mut previous = 0.;
    for value in values {
        if !value.is_finite() || count == LIMIT {
            return None;
        }
        if count > 0 {
            integral += step * (previous + value) * 0.5;
        }
        previous = value;
        count += 1;
        min = min.min(value);
        max = max.max(value);
        sum += value;
        squares += value * value;
    }
    if count == 0 || ![sum, squares, integral].into_iter().all(f64::is_finite) {
        return None;
    }
    Some(Statistics {
        count,
        max,
        min,
        mean: sum / count as f64,
        squared_mean: (squares / count as f64).sqrt(),
        integral,
    })
}

/// Evaluate once per sample on `[xmin, xmax]` with a positive step.
/// Derivative indices outside `0..=3` select the value, as in GetDerN.
/// Invalid inputs, non-progressing grids and over one million samples fail.
pub fn analyze(
    mut f: impl FnMut(f64) -> Sample,
    xmin: f64,
    xmax: f64,
    step: f64,
    derivative: i32,
) -> Option<Statistics> {
    let index = match derivative {
        1..=3 => derivative as usize,
        _ => 0,
    };
    let xs = grid(xmin, xmax, step, false)?;
    summarize(xs.into_iter().map(|x| f(x)[index]), step)
}

/// Return `[x, value, ...derivatives]` through order 0 to 3. Chrono's
/// SampleUpToDerN makes exactly `trunc((xmax - xmin) / step)` rows, which
/// can be zero. The same grid limits as [analyze] apply.
pub fn sample_up_to(
    mut f: impl FnMut(f64) -> Sample,
    xmin: f64,
    xmax: f64,
    step: f64,
    order: usize,
) -> Option<Vec<Vec<f64>>> {
    if order > 3 {
        return None;
    }
    grid(xmin, xmax, step, true)?
        .into_iter()
        .map(|x| {
            let sample = f(x);
            let values = &sample[..=order];
            if !values.iter().all(|y| y.is_finite()) {
                return None;
            }
            let mut row = Vec::with_capacity(order + 2);
            row.push(x);
            row.extend_from_slice(values);
            Some(row)
        })
        .collect()
}

/// ChFunction::OutputToASCIIFile takes a sample count. Advance by repeated
/// addition, including the final argument even if it rounds past xmax.
pub(crate) fn ascii_grid(xmin: f64, xmax: f64, samples: usize) -> Option<Vec<f64>> {
    if !(2..=LIMIT).contains(&samples) {
        return None;
    }
    let step = (xmax - xmin) / (samples - 1) as f64;
    if !step.is_finite() || step <= 0. {
        return None;
    }
    let mut points = Vec::with_capacity(samples);
    let mut x = xmin;
    points.push(x);
    for _ in 1..samples {
        let next = x + step;
        if !next.is_finite() || next <= x {
            return None;
        }
        points.push(next);
        x = next;
    }
    Some(points)
}

/// Return the X-Y records written by ChFunction::OutputToASCIIFile.
/// Use a printable ASCII delimiter or tab and 2 to 1,000,000 samples.
pub fn output_ascii(
    mut f: impl FnMut(f64) -> f64,
    xmin: f64,
    xmax: f64,
    samples: usize,
    delimiter: char,
) -> Option<String> {
    if !matches!(delimiter, '\t' | ' '..='~') {
        return None;
    }
    let mut out = String::new();
    for x in ascii_grid(xmin, xmax, samples)? {
        let y = f(x);
        if !y.is_finite() {
            return None;
        }
        crate::math::stream::write_number(&mut out, x, 8).ok()?;
        out.push(delimiter);
        crate::math::stream::write_number(&mut out, y, 8).ok()?;
        out.push('\n');
    }
    Some(out)
}
