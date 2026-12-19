//! Full double-wishbone suspension and standalone spring-damper force laws.
use super::{
    coupled::COUPLINGS,
    geometry::{DATA, INPUT},
    shafts::TRAIN,
    WORLD,
};
use crate::{axle::DoubleSpec, math::Vec3, tsda::ForceLaw};

/// Return the spring ID for a JSON force law between body-local anchors.
#[no_mangle]
pub extern "C" fn tsda_add(
    a: usize,
    b: usize,
    ax: f64,
    ay: f64,
    az: f64,
    bx: f64,
    by: f64,
    bz: f64,
) -> i32 {
    let law = INPUT.with_borrow(|bytes| ForceLaw::from_json(std::str::from_utf8(bytes).ok()?));
    let Some(law) = law else {
        return -1;
    };
    WORLD.with_borrow_mut(|world| {
        world
            .add_tsda(a, b, Vec3::new(ax, ay, az), Vec3::new(bx, by, bz), law)
            .ok()
            .and_then(|id| i32::try_from(id).ok())
            .unwrap_or(-1)
    })
}

/// Use -1 to anchor the tie rods to the chassis. Each ID pair is left/right,
/// except the hinge and ball rows, which are upper/lower for each side.
#[no_mangle]
pub extern "C" fn double_axle_add(
    chassis: usize,
    x: f64,
    y: f64,
    z: f64,
    left: f64,
    right: f64,
    steering: i32,
) -> usize {
    const SIZE: usize = 29;
    let location = Vec3::new(x, y, z);
    if !location.is_finite() || !left.is_finite() || !right.is_finite() || steering < -1 {
        return 0;
    }
    let steering = usize::try_from(steering).ok();
    let spec = INPUT.with_borrow(|bytes| DoubleSpec::from_json(std::str::from_utf8(bytes).ok()?));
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
                    spec.install(
                        world,
                        train,
                        couplings,
                        chassis,
                        location,
                        [left, right],
                        steering,
                    )
                })
            })
        });
        let Some(axle) = axle else {
            return 0;
        };
        for pair in [
            axle.spindles,
            axle.hubs,
            axle.shafts,
            axle.couplings,
            axle.uprights,
            axle.shocks,
            axle.upper,
            axle.lower,
            axle.springs,
            axle.tierods,
            axle.hinges[0],
            axle.hinges[1],
            axle.balls[0],
            axle.balls[1],
        ] {
            data.extend(pair.map(|id| id as f64));
        }
        data.push(axle.track);
        debug_assert_eq!(data.len(), SIZE);
        data.len()
    })
}
