//! Rigid anti-roll bar assembly in the rigid-body world.
use super::{
    geometry::{DATA, INPUT},
    WORLD,
};
use crate::{
    antiroll::{AntirollBar, AntirollBarSpec},
    math::Vec3,
};

/// Read the UTF-8 JSON specification and attach both drop links to the
/// independent suspension supports. All three bodies must be distinct.
/// Return arm IDs, chassis and center hinge IDs, and drop link IDs in DATA.
#[no_mangle]
pub extern "C" fn antiroll_add(
    chassis: usize,
    left_support: usize,
    right_support: usize,
    x: f64,
    y: f64,
    z: f64,
) -> usize {
    let location = Vec3::new(x, y, z);
    if !location.is_finite() {
        return 0;
    }
    let spec =
        INPUT.with_borrow(|bytes| AntirollBarSpec::from_json(std::str::from_utf8(bytes).ok()?));
    let Some(spec) = spec else {
        return 0;
    };
    let supports = [left_support, right_support];
    DATA.with_borrow_mut(|data| {
        data.clear();
        if data.try_reserve_exact(6).is_err() {
            return 0;
        }
        let bar = WORLD.with_borrow_mut(|world| spec.install(world, chassis, supports, location));
        let Some(bar) = bar else {
            return 0;
        };
        write_bar(data, bar);
        data.len()
    })
}

pub(super) fn write_bar(data: &mut Vec<f64>, bar: AntirollBar) {
    for pair in [bar.arms, bar.hinges, bar.droplinks] {
        data.extend(pair.map(|id| id as f64));
    }
}
