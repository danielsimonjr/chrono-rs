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
pub extern "C" fn random_get() -> f64 {
    STREAM.with_borrow_mut(Random::get)
}

#[no_mangle]
pub extern "C" fn random_scalar(kind: u32, a: f64, b: f64) -> f64 {
    let distribution = match kind {
        0 => Distribution::constant(a),
        1 => Distribution::uniform(a, b),
        2 => Distribution::normal(a, b),
        3 => Distribution::weibull(a, b),
        4 => Distribution::zhang(a, b),
        _ => None,
    };
    distribution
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
