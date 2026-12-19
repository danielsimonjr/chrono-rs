//! Rigid axle installation in the coupled rigid-body and shaft system.
use super::{
    coupled::COUPLINGS,
    geometry::{DATA, INPUT},
    shafts::TRAIN,
    WORLD,
};
use crate::{axle::RigidAxleSpec, math::Vec3};

/// Read one UTF-8 axle description and return left/right spindle, hub,
/// shaft and coupling IDs, optional tube and pin IDs (-1 if absent), and
/// track width. The return value is the number of doubles, or zero on failure.
#[no_mangle]
pub extern "C" fn rigid_axle_add(
    chassis: usize,
    x: f64,
    y: f64,
    z: f64,
    left: f64,
    right: f64,
) -> usize {
    let location = Vec3::new(x, y, z);
    if !location.is_finite() || !left.is_finite() || !right.is_finite() {
        return 0;
    }
    let spec =
        INPUT.with_borrow(|bytes| RigidAxleSpec::from_json(std::str::from_utf8(bytes).ok()?));
    let Some(spec) = spec else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        // Reserve before installation so allocation failure cannot orphan parts.
        data.clear();
        if data.try_reserve_exact(11).is_err() {
            return 0;
        }
        let axle = WORLD.with_borrow_mut(|world| {
            TRAIN.with_borrow_mut(|train| {
                COUPLINGS.with_borrow_mut(|couplings| {
                    spec.install(world, train, couplings, chassis, location, [left, right])
                })
            })
        });
        let Some(axle) = axle else {
            return 0;
        };
        // Every wasm32 index is exactly representable as an f64.
        for pair in [axle.spindles, axle.hubs, axle.shafts, axle.couplings] {
            data.extend(pair.map(|id| id as f64));
        }
        data.extend([
            axle.tube.map_or(-1., |id| id as f64),
            axle.pin.map_or(-1., |id| id as f64),
            axle.track,
        ]);
        data.len()
    })
}
