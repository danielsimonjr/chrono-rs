//! The truck vehicle classes of [crate::vehicle_models::trucks] in the coupled scene.
use super::{coupled::COUPLINGS, geometry::DATA, shafts::TRAIN, WORLD};
use crate::{
    math::{Frame, Quat, Vec3},
    vehicle_models::{self, trucks},
    wheeled::{Axle, ShaftVehicleSpec},
};
use std::cell::RefCell;

thread_local! {
    // The axles of the last truck vehicle that truck_vehicle_add installed, in vehicle order.
    static AXLES: RefCell<Vec<Axle>> = const { RefCell::new(Vec::new()) };
}

// The descriptions that truck_vehicle_add takes, by model code.
const MODELS: [&str; 2] = ["Duro_Vehicle", "U401_Vehicle"];

fn spec(name: &str) -> Option<ShaftVehicleSpec> {
    let files = vehicle_models::input_files(name)?;
    let parts = files.iter().map(|(k, v)| (*k, v.as_str())).collect();
    ShaftVehicleSpec::from_json(&vehicle_models::json(name)?, &parts)
}

/// Install the vehicle class of `model` (0 `Duro_Vehicle` with the roll
/// stabilizer of its Initialize, 1 `U401_Vehicle`) from its description in
/// the scene, the reference frame at the position (m) and unit quaternion,
/// with the forward speed (m/s) and the four spindle speeds (rad/s). DATA
/// holds the body count of the world, the chassis body, then for Duro the six
/// stabilizer bodies and its ten joints. Returns the DATA length, or 0 with
/// the scene unchanged for an unknown model or an invalid pose.
#[no_mangle]
pub extern "C" fn truck_vehicle_add(
    model: u32,
    x: f64,
    y: f64,
    z: f64,
    qw: f64,
    qx: f64,
    qy: f64,
    qz: f64,
    speed: f64,
    fl: f64,
    fr: f64,
    rl: f64,
    rr: f64,
) -> usize {
    let Some(spec) = MODELS.get(model as usize).and_then(|name| spec(name)) else {
        return 0;
    };
    let frame = Frame::new(Vec3::new(x, y, z), Quat::new(qw, qx, qy, qz));
    let spin = [fl, fr, rl, rr];
    let installed = WORLD.with_borrow_mut(|world| {
        TRAIN.with_borrow_mut(|train| {
            COUPLINGS.with_borrow_mut(|links| {
                let (car, stabilizer) = if model == 0 {
                    let (car, s) =
                        trucks::install_duro(&spec, (world, train, links), frame, speed, spin)?;
                    (car, Some(s))
                } else {
                    (spec.install(world, train, links, frame, speed, spin)?, None)
                };
                Some((car, stabilizer, world.bodies().len()))
            })
        })
    });
    let Some((car, stabilizer, count)) = installed else {
        return 0;
    };
    let chassis = car.chassis.body;
    AXLES.with_borrow_mut(|axles| *axles = vec![car.front, car.rear]);
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend([count as f64, chassis as f64]);
        if let Some(s) = stabilizer {
            data.extend(s.bodies().map(|id| id as f64));
            data.extend(s.joints().map(|id| id as f64));
        }
        data.len()
    })
}

/// [trucks::spring_query] and [trucks::shock_query] of side `side` (0 left, 1
/// right) of axle `axle` of the last vehicle of [truck_vehicle_add]: DATA
/// holds the spring length (m), deformation (m) and force (N), then the shock
/// length (m), velocity (m/s) and force (N). Returns 6, or 0 for an axle or
/// side out of range or IDs that no longer match the world.
#[no_mangle]
pub extern "C" fn truck_suspension_query(axle: usize, side: usize) -> usize {
    let values = AXLES.with_borrow(|axles| {
        let list: Vec<&Axle> = axles.iter().collect();
        WORLD.with_borrow(|world| {
            let spring = trucks::spring_query(&list, world, axle, side)?;
            let shock = trucks::shock_query(&list, world, axle, side)?;
            Some([
                spring.length,
                spring.deformation,
                spring.force,
                shock.length,
                shock.velocity,
                shock.force,
            ])
        })
    });
    let Some(values) = values else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend(values);
        data.len()
    })
}
