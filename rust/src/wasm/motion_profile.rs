use super::geometry::DATA;
use crate::motion_profile::{const_acc, fillet3};

/// Write value and derivatives one through three into the shared output.
#[no_mangle]
pub extern "C" fn motion_profile_sample(
    kind: u32,
    x: f64,
    a: f64,
    b: f64,
    c: f64,
    d: f64,
    e: f64,
) -> usize {
    let result = match kind {
        0 if e == 0. => const_acc(x, a, b, c, d),
        1 => fillet3(x, a, b, c, d, e),
        _ => return 0,
    };
    if !result.into_iter().all(f64::is_finite) {
        return 0;
    }
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend(result);
        data.len()
    })
}
