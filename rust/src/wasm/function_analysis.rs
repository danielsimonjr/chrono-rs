use super::geometry::{DATA, INPUT};
use crate::function_analysis::{ascii_grid, grid, output_ascii, summarize};

/// Grid size plus one distinguishes empty sampling tables from invalid inputs.
#[no_mangle]
pub extern "C" fn analysis_grid(xmin: f64, xmax: f64, step: f64, table: u32) -> usize {
    let Some(xs) = grid(xmin, xmax, step, table != 0) else {
        return 0;
    };
    let result = xs.len() + 1;
    DATA.with(|slot| slot.replace(xs));
    result
}

/// Reduce a pre-sampled scalar component from mesh_values.
#[no_mangle]
pub extern "C" fn analysis_statistics(step: f64) -> usize {
    DATA.with_borrow_mut(|data| {
        let Some(stats) = summarize(data.iter().copied(), step) else {
            return 0;
        };
        data.clear();
        data.extend([
            stats.count as f64,
            stats.max,
            stats.min,
            stats.mean,
            stats.squared_mean,
            stats.integral,
        ]);
        data.len()
    })
}

/// Arguments for the host callback in OutputToASCIIFile.
#[no_mangle]
pub extern "C" fn analysis_ascii_grid(xmin: f64, xmax: f64, samples: usize) -> usize {
    let Some(xs) = ascii_grid(xmin, xmax, samples) else {
        return 0;
    };
    DATA.with(|slot| slot.replace(xs));
    samples
}

/// Read one callback value per row from DATA. Return the byte length via
/// the usual mesh_text interface, zero on invalid data.
#[no_mangle]
pub extern "C" fn analysis_ascii(xmin: f64, xmax: f64, delimiter: u32) -> usize {
    let result = DATA.with_borrow(|values| {
        let mut iter = values.iter().copied();
        output_ascii(
            |_| iter.next().unwrap_or(f64::NAN),
            xmin,
            xmax,
            values.len(),
            char::from_u32(delimiter)?,
        )
    });
    let Some(text) = result else {
        return 0;
    };
    let len = text.len();
    INPUT.with(|slot| slot.replace(text.into_bytes()));
    len
}

#[no_mangle]
pub extern "C" fn analysis_coefficients(kind: u32, a: f64, b: f64, duration: f64) -> usize {
    use crate::functions::MotionCoefficients;
    let c = match kind {
        0 => MotionCoefficients::default(),
        1 => MotionCoefficients::POLY23,
        2 => MotionCoefficients::POLY345,
        3 => match MotionCoefficients::const_acc(a, b, duration) {
            Some(c) => c,
            None => return 0,
        },
        _ => return 0,
    };
    DATA.with_borrow_mut(|out| {
        out.clear();
        out.extend([c.positive_acceleration, c.negative_acceleration, c.velocity]);
        out.len()
    })
}
