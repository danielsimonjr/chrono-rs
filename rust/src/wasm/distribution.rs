//! Each Wasm instance owns its random stream and the active lookup table.
use super::geometry::DATA;
use crate::distribution::{Distribution, Random};
use std::cell::RefCell;

thread_local! {
    static STREAM: RefCell<Random> = RefCell::new(Random::new(5489));
    static TABLE: RefCell<Option<Distribution>> = const { RefCell::new(None) };
}

#[no_mangle]
pub extern "C" fn random_seed(seed: u32) {
    STREAM.with_borrow_mut(|stream| stream.reseed(seed));
}

#[no_mangle]
pub extern "C" fn random_set_seed(seed: f64) -> bool {
    STREAM.with_borrow_mut(|stream| stream.set_seed(seed))
}

#[no_mangle]
pub extern "C" fn random_get() -> f64 {
    STREAM.with_borrow_mut(Random::get)
}

fn scalar(kind: u32, a: f64, b: f64) -> Option<Distribution> {
    match kind {
        0 => Distribution::constant(a),
        1 => Distribution::uniform(a, b),
        2 => Distribution::normal(a, b),
        3 => Distribution::weibull(a, b),
        4 => Distribution::zhang(a, b),
        _ => None,
    }
}

/// Query scalar distribution parameters without consuming a random draw.
#[no_mangle]
pub extern "C" fn random_parameters(kind: u32, a: f64, b: f64) -> usize {
    let Some(distribution) = scalar(kind, a, b) else {
        return 0;
    };
    let Some((first, second)) = distribution
        .normal_parameters()
        .or_else(|| distribution.weibull_parameters())
        .or_else(|| distribution.zhang_parameters())
    else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend([first, second]);
    });
    2
}

#[no_mangle]
pub extern "C" fn random_scalar(kind: u32, a: f64, b: f64) -> f64 {
    scalar(kind, a, b)
        .and_then(|d| STREAM.with_borrow_mut(|rng| d.sample(rng)))
        .unwrap_or(f64::NAN)
}

#[no_mangle]
pub extern "C" fn random_table(continuous: bool) -> i32 {
    DATA.with_borrow_mut(|data| {
        let (points, []) = data.as_chunks::<2>() else {
            return -1;
        };
        let table = if continuous {
            Distribution::continuum(points)
        } else {
            Distribution::discrete(points)
        };
        let Some(table) = table else {
            return -1;
        };
        let Some((x, cdf)) = table.cdf() else {
            return -1;
        };
        data.clear();
        data.extend_from_slice(x);
        data.extend_from_slice(cdf);
        TABLE.with_borrow_mut(|slot| *slot = Some(table));
        data.len() as i32
    })
}

#[no_mangle]
pub extern "C" fn random_quantile(probability: f64) -> f64 {
    TABLE
        .with_borrow(|table| table.as_ref()?.quantile(probability))
        .unwrap_or(f64::NAN)
}

/// Return the original x,y pairs interleaved, retaining the active table.
#[no_mangle]
pub extern "C" fn random_points() -> usize {
    TABLE.with_borrow(|slot| {
        let Some(points) = slot.as_ref().and_then(Distribution::probability_points) else {
            return 0;
        };
        DATA.with_borrow_mut(|data| {
            data.clear();
            data.extend_from_slice(points.as_flattened());
            data.len()
        })
    })
}
