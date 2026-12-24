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

/// ChAntirollBarRSD composite inertia of a bar from [antiroll_add]: pass its
/// six handles (arms, hinges, droplinks), the chassis body and the location
/// given at installation. DATA receives the mass (kg), the center of mass
/// (m) and the row-major inertia (kg m^2) in the bar frame. Returns 13, or 0
/// for an unknown body or a nonfinite location.
#[allow(clippy::too_many_arguments)]
#[no_mangle]
pub extern "C" fn antiroll_inertia(
    left: usize,
    right: usize,
    hinge_chassis: usize,
    hinge_center: usize,
    link_left: usize,
    link_right: usize,
    chassis: usize,
    x: f64,
    y: f64,
    z: f64,
) -> usize {
    let bar = AntirollBar {
        arms: [left, right],
        hinges: [hinge_chassis, hinge_center],
        droplinks: [link_left, link_right],
    };
    let total =
        WORLD.with_borrow(|world| bar.inertia_properties(world, chassis, Vec3::new(x, y, z)));
    let Some(total) = total else { return 0 };
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend([total.mass, total.com.x, total.com.y, total.com.z]);
        data.extend(total.inertia.iter().flatten());
        data.len()
    })
}
