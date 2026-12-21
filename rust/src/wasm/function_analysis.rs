use super::geometry::DATA;
use crate::function_analysis::{grid, summarize};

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
