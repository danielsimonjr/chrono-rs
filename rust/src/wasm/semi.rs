//! Semi-trailing arm suspension for the coupled system.
use super::{
    coupled::COUPLINGS,
    geometry::{DATA, INPUT},
    shafts::TRAIN,
    WORLD,
};
use crate::{
    axle::{SemiAxle, SemiSpec},
    math::Vec3,
};

/// Install a suspension from the UTF-8 JSON input buffer. The location
/// is chassis-local. Return 19 values in DATA or zero on failure.
#[no_mangle]
pub extern "C" fn semi_axle_add(
    chassis: usize,
    x: f64,
    y: f64,
    z: f64,
    left: f64,
    right: f64,
) -> usize {
    const SIZE: usize = 19;
    let location = Vec3::new(x, y, z);
    if !location.is_finite() || !left.is_finite() || !right.is_finite() {
        return 0;
    }
    let spec = INPUT.with_borrow(|bytes| SemiSpec::from_json(std::str::from_utf8(bytes).ok()?));
    let Some(spec) = spec else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        if data.try_reserve_exact(SIZE).is_err() {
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
        write_semi(data, axle);
        debug_assert_eq!(data.len(), SIZE);
        data.len()
    })
}

/// Left/right component IDs (a pivot hinge that is a bushing is -1), the track width in metres, then the left/right
/// pivot bushings (-1 for a rigid pivot).
pub(super) fn write_semi(data: &mut Vec<f64>, axle: SemiAxle) {
    let optional = |id: Option<usize>| id.map_or(-1., |id| id as f64);
    for pair in [
        axle.spindles,
        axle.hubs,
        axle.shafts,
        axle.couplings,
        axle.arms,
    ] {
        data.extend(pair.map(|id| id as f64));
    }
    data.extend(axle.hinges.map(optional));
    for pair in [axle.springs, axle.shocks] {
        data.extend(pair.map(|id| id as f64));
    }
    data.push(axle.track);
    data.extend(axle.bushings.map(optional));
}
